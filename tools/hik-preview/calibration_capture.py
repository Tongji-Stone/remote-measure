"""Capture OpenCV Gray-code sequences for procam-calibration on Windows."""
import ctypes
import builtins
import argparse
import sys
import time
import json
from pathlib import Path
from datetime import datetime
from concurrent.futures import ThreadPoolExecutor
from collections import deque
from contextlib import closing, nullcontext
from m8_projection import UsbProjector, SIZE as M8_SIZE, SETTLE_SECONDS as M8_SETTLE, PERIOD_SECONDS as M8_PERIOD, MAX_OVERLAPPED_EXPOSURE_US

ctypes.windll.user32.SetProcessDpiAwarenessContext(ctypes.c_void_p(-4))
from preview import *

OUT = Path(__file__).resolve().parents[2] / 'data' / 'procam_calibration'
WAIT_SECONDS = 0.01  # UI/projector event processing for non-capture resets
PROJECTOR_SETTLE_SECONDS = 0.10  # conservative allowance; verify with the physical projector
# On the physical projector, 100 ms still produced intermittent brightening of dark stripes.
HIK_CALIBRATION_SETTLE_SECONDS = 0.15
HIK_CALIBRATION_FALLBACK_SETTLE_SECONDS = 0.25
HIK_AUTOMATIC_SCAN_SETTLE_SECONDS = 0.25
TEXTURE_GRAY_LEVEL = 64
COLOR_CALIBRATION_BOARD_LEVEL = 96


def show_pattern(pattern, seconds, ui, project=None):
    started = time.perf_counter()
    if project is None:
        cv2.imshow('Projector', pattern)
        cv2.waitKey(1)
    else:
        project.show(pattern)
    wait_until(time.perf_counter() + seconds, ui)
    return time.perf_counter() - started


def wait_until(deadline, ui):
    while True:
        if ui is not None and ui.cancelled():raise CaptureInterrupted('用户停止；不完整的一组已标记为中断')
        remaining = deadline-time.perf_counter()
        if remaining <= 0:break
        cv2.waitKey(max(1,min(20,int(remaining*1000))))


def capture_projected_pattern(camera, pattern, exposure_us, ui=None, settle_seconds=PROJECTOR_SETTLE_SECONDS,
                              software_trigger=False, discard_frames=1, project=None):
    """Hold the pattern through HDMI settling and exposure, then flush stale frames."""
    if exposure_us <= 0 or settle_seconds < 0:
        raise ValueError('曝光时间或投影稳定等待时间无效')
    timings = {'exposure_us': float(exposure_us), 'projector_settle_margin_seconds': float(settle_seconds)}
    hold = settle_seconds if software_trigger else settle_seconds + exposure_us / 1_000_000.0
    timings['projection_display_wait_seconds'] = show_pattern(pattern, hold, ui, project=project)
    if software_trigger:
        return capture_triggered_hik_frame(camera, ui, timings), timings
    return capture_hik_frame(camera, ui, timings, discard_frames), timings


def capture_hik_frame(camera, ui, timings=None, discard_frames=1):
    if timings is None:
        timings = {}
    tick = time.perf_counter()
    check(camera.MV_CC_ClearImageBuffer(), 'Clear camera buffer')
    timings['clear_buffer_seconds'] = time.perf_counter() - tick
    discarded = {'buffer_wait_seconds': 0., 'conversion_and_release_seconds': 0.}
    for _ in range(discard_frames):
        sample = {}
        get_frame(camera, sample)
        for field in ('buffer_wait_seconds', 'conversion_and_release_seconds'):
            discarded[field] += sample[field]
        if ui is not None and ui.cancelled():
            raise CaptureInterrupted('用户停止；不完整的一组已标记为中断')
    timings['discarded_frame'] = discarded
    timings['saved_frame'] = {}
    return get_frame(camera, timings['saved_frame'])


def capture_triggered_hik_frame(camera, ui, timings=None, after_trigger=None):
    if ui is not None and ui.cancelled():
        raise CaptureInterrupted('用户停止；不完整的一组已标记为中断')
    started = time.perf_counter()
    check(camera.MV_CC_ClearImageBuffer(), 'Clear buffer before software trigger')
    if timings is not None:
        timings['clear_buffer_seconds'] = time.perf_counter() - started
        timings['saved_frame'] = {}
    check(camera.MV_CC_SetCommandValue('TriggerSoftware'), 'Trigger Hikvision exposure')
    if after_trigger is not None:
        after_trigger()
    return get_frame(camera, timings['saved_frame'] if timings is not None else None)


def overlapped_projection(camera, patterns, exposure_us, ui, project, settle=M8_SETTLE, period=M8_PERIOD):
    """Schedule only one pattern ahead, anchored to the last actual send and trigger."""
    with ThreadPoolExecutor(max_workers=1) as sender:
        def submit_at(pattern, deadline):
            while (remaining := deadline - time.perf_counter()) > 0:
                if ui is not None and ui.cancelled():
                    raise CaptureInterrupted('用户停止 USB 投影采集')
                time.sleep(min(remaining, .010))
            if ui is not None and ui.cancelled():
                raise CaptureInterrupted('用户停止 USB 投影采集')
            return project.show(pattern)

        upcoming = sender.submit(submit_at, patterns[0], 0.)
        for index in range(len(patterns)):
            started = time.perf_counter()
            sent = upcoming.result()
            wait_until(sent + settle, ui)
            timings = {'exposure_us': exposure_us, 'projector_settle_margin_seconds': settle,
                       'projection_display_wait_seconds': time.perf_counter() - started,
                       'projection_period_seconds': period}

            def schedule_next():
                nonlocal upcoming
                triggered = time.perf_counter()
                timings['trigger_after_pattern_command_seconds'] = triggered - sent
                if index + 1 < len(patterns):
                    # Preserve the verified command gap after triggering, even when the host ran late.
                    deadline = max(sent + period, triggered + (period - settle))
                    upcoming = sender.submit(submit_at, patterns[index + 1], deadline)

            yield capture_triggered_hik_frame(camera, ui, timings, after_trigger=schedule_next), timings


def resolve_overlap(exposure_us, gain_db, profile):
    if isinstance(profile, dict):
        try:
            if (abs(float(profile['exposure_us']) - exposure_us) <= 1
                    and abs(float(profile['gain_db']) - gain_db) <= .05):
                if profile.get('passed') is False:
                    return None
                settle, period = float(profile['settle_seconds']), float(profile['period_seconds'])
                if .09 <= settle <= .20 and settle < period <= .60 and period - settle >= exposure_us / 1e6 + .0149:
                    return settle, period
        except (KeyError, TypeError, ValueError):
            pass
    return (M8_SETTLE, M8_PERIOD) if 0 < exposure_us <= MAX_OVERLAPPED_EXPOSURE_US else None


def save_frame(path, img):
    start = time.perf_counter()
    ok, encoded = cv2.imencode('.png', img, [cv2.IMWRITE_PNG_COMPRESSION, 1])
    encoded_at = time.perf_counter()
    if not ok:
        raise RuntimeError(f'Image encoding failed: {path}')
    encoded.tofile(str(path))
    return {'encode_seconds': encoded_at - start, 'write_seconds': time.perf_counter() - encoded_at}


def capture_texture(folder, projector_shape, read_frame, project=None, ui=None):
    show_pattern(np.full(projector_shape, TEXTURE_GRAY_LEVEL, dtype=np.uint8),
                 M8_SETTLE if project else PROJECTOR_SETTLE_SECONDS, ui, project=project)
    frame, settings = read_frame()
    filename = 'texture.png'
    save_frame(folder / filename, frame)
    return {'status': 'complete', 'file': filename, 'selected_gray_level': TEXTURE_GRAY_LEVEL,
            'camera': 'FHD C3 Camera', 'settings': settings}


def monitors():
    rects = []
    class RECT(ctypes.Structure):
        _fields_ = [('left', ctypes.c_long), ('top', ctypes.c_long), ('right', ctypes.c_long), ('bottom', ctypes.c_long)]
    callback_type = ctypes.WINFUNCTYPE(ctypes.c_int, ctypes.c_void_p, ctypes.c_void_p, ctypes.POINTER(RECT), ctypes.c_longlong)
    def callback(monitor, dc, rect, data):
        r = rect.contents
        rects.append((r.left, r.top, r.right-r.left, r.bottom-r.top))
        return 1
    callback_ref = callback_type(callback)
    ctypes.windll.user32.EnumDisplayMonitors(None, None, callback_ref, 0)
    return rects


def get_frame(cam, timing=None):
    frame = MV_FRAME_OUT()
    start = time.perf_counter()
    check(cam.MV_CC_GetImageBuffer(frame, 4000), 'Receiving frame')
    acquired = time.perf_counter()
    frame_number = int(frame.stFrameInfo.nFrameNum)
    frame_exposure_us = float(frame.stFrameInfo.fExposureTime)
    try:
        width, height = frame.stFrameInfo.nWidth, frame.stFrameInfo.nHeight
        buf = (c_ubyte * (width * height))()
        conv = MV_CC_PIXEL_CONVERT_PARAM_EX()
        conv.nWidth, conv.nHeight = width, height
        conv.pSrcData, conv.nSrcDataLen = frame.pBufAddr, frame.stFrameInfo.nFrameLen
        conv.enSrcPixelType = frame.stFrameInfo.enPixelType
        conv.enDstPixelType = PixelType_Gvsp_Mono8
        conv.pDstBuffer, conv.nDstBufferSize = buf, width * height
        check(cam.MV_CC_ConvertPixelTypeEx(conv), 'Converting frame')
        return np.frombuffer(buf, dtype=np.uint8).reshape(height, width).copy()
    finally:
        cam.MV_CC_FreeImageBuffer(frame)
        if timing is not None:
            timing['buffer_wait_seconds'] = acquired - start
            timing['conversion_and_release_seconds'] = time.perf_counter() - acquired
            timing['camera_frame_number'] = frame_number
            timing['camera_exposure_us'] = frame_exposure_us


class CaptureInterrupted(Exception):
    pass


CAMERA_NAMES = {'hik': '海康相机', 'usb': 'FHD C3 Camera'}


def collect_calibration(patterns, projector_size, camera, hik_error, read_usb, ui, hik_triggered=False,
                        project=None, timing_profile=None, calibration_motion=None, board_detector=None):
    active = {}
    usb_settings = None
    exposure_seconds = 0.
    gain_db = 0.
    def hik_preview():
        return capture_triggered_hik_frame(camera, ui) if hik_triggered else get_frame(camera)

    if camera is not None:
        try:
            exposure = MVCC_FLOATVALUE()
            check(camera.MV_CC_GetFloatValue('ExposureTime', exposure), 'Read locked exposure')
            exposure_seconds = float(exposure.fCurValue) / 1e6
            if camera.MV_CC_GetFloatValue('Gain', exposure) == 0:
                gain_db = float(exposure.fCurValue)
            ui.show_frame(hik_preview())
            active['hik'] = hik_preview if hik_triggered else lambda: capture_hik_frame(camera, ui, discard_frames=2)
        except CaptureInterrupted:
            raise
        except Exception as exc:
            hik_error = str(exc)
    if hik_error:
        ui.log(f'海康相机不可用：{hik_error}')
    try:
        _, usb_settings = read_usb(wait_for_camera=True)
        active['usb'] = lambda: read_usb()[0]
    except CaptureInterrupted:
        raise
    except Exception as exc:
        ui.log(f'FHD C3 Camera 不可用：{exc}')
    if not active:
        raise RuntimeError('两台相机均不可用，无法开始标定采集')

    def log_mode():
        label = '双相机' if len(active) == 2 else '单相机'
        ui.log(f'标定采集使用{label}：' + '、'.join(CAMERA_NAMES[key] for key in active))

    def drop_camera(key, exc, view):
        del active[key]
        view['cameras'][key] = 'incomplete'
        ui.log(f'{CAMERA_NAMES[key]} 标定序列中断：{exc}')
        if not active:
            raise RuntimeError('标定相机均已停止取流') from exc
        log_mode()

    log_mode()
    session = OUT / ('calibration_' + datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
    session.mkdir(parents=True)
    session_file = session / 'session.json'
    manifest = {'mode': 'calibration', 'created': datetime.now().isoformat(timespec='seconds'),
                'projector_pixels': list(projector_size), 'pattern_count': len(patterns),
                'cameras': list(active), 'views': [], 'projection_backend': 'm8_usb' if project else 'hdmi'}
    if board_detector is not None:
        manifest['target'] = board_detector.target.spec
    if calibration_motion is not None:
        manifest['motion'] = calibration_motion.settings()
        manifest['skipped_poses'] = []
    if 'hik' in active:
        method = 'software_trigger' if hik_triggered else 'continuous_discard_two'
        hik_settle = ((M8_SETTLE if project else HIK_CALIBRATION_SETTLE_SECONDS) if hik_triggered
                       else HIK_CALIBRATION_FALLBACK_SETTLE_SECONDS)
        hik_hold = hik_settle if project and hik_triggered else hik_settle + exposure_seconds
        manifest['hik_timing'] = {'method': method, 'projector_settle_seconds': hik_settle,
                                  'exposure_us': exposure_seconds * 1e6,
                                  'projector_wait_before_capture_seconds': hik_hold}
        label = '软件触发' if hik_triggered else '连续取流，丢弃两帧'
        ui.log(f'海康标定：切图后等待 {hik_hold * 1000:.1f} ms，{label}，曝光 {exposure_seconds * 1000:.1f} ms。')
    if usb_settings is not None:
        manifest['usb_settings'] = usb_settings
        ui.log(f"FHD C3 标定曝光 {usb_settings['exposure_us']:.0f} 微秒，增益 {usb_settings['gain']}。")

    def save_session():
        session_file.write_text(json.dumps(manifest, ensure_ascii=False, indent=2), encoding='utf-8')

    save_session()
    ui.calibration_session(session)
    ui.log(f'标定采集目录：{session}')
    planned_poses = iter(calibration_motion.poses) if calibration_motion else None
    completed = 0
    while not ui.cancelled():
        cv2.waitKey(15)
        motion_record = None
        board_frames = {}
        if planned_poses is not None:
            pose = next(planned_poses, None)
            if pose is None:
                break
            ui.set_capturing(True)
            try:
                index = completed + len(manifest['skipped_poses']) + 1
                ui.pose_progress(index, len(calibration_motion.poses))
                ui.log(f'标定姿态 {index}/{len(calibration_motion.poses)}：旋转 {pose.record()["nominal_yaw_degrees"]:.1f}°，俯仰指令 {pose.tilt_degrees:g}°。')
                motion_record = calibration_motion.move_to(pose)
                board_light = np.full_like(patterns[-2], COLOR_CALIBRATION_BOARD_LEVEL)
                hold = M8_SETTLE if project else PROJECTOR_SETTLE_SECONDS
                show_pattern(board_light, hold + max(exposure_seconds, (usb_settings or {}).get('exposure_us', 0) / 1e6),
                             ui, project=project)
                for key, read in active.items():
                    try:
                        frame = read()
                        preview = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB) if key == 'usb' else frame
                        result = board_detector.detect(preview)
                        if result['count'] >= 6:
                            board_frames[key] = frame
                        if key == 'hik':
                            ui.show_frame(frame)
                        ui.log(f'{CAMERA_NAMES[key]}：识别到 {result["count"]} 个标定角点。')
                    except CaptureInterrupted:
                        raise
                    except Exception as exc:
                        ui.log(f'{CAMERA_NAMES[key]} 角点预检失败：{exc}')
                if not board_frames:
                    manifest['skipped_poses'].append({**motion_record, 'reason': 'board_not_detected'})
                    save_session()
                    ui.log('跳过此姿态。可用相机均未识别到足够角点。')
                    if index == 1:
                        raise RuntimeError('中间姿态未识别到标定板，已停止扫角。请检查视野、板规格和曝光。')
                    continue
            finally:
                ui.set_capturing(False)
        elif 'hik' in active:
            try:
                ui.show_frame(hik_preview())
            except CaptureInterrupted:
                raise
            except Exception as exc:
                ui.log(f'海康相机停止取流：{exc}')
                del active['hik']
                if not active:
                    raise RuntimeError('标定相机均已停止取流') from exc
                log_mode()
        if planned_poses is None and ui.poll_key() != 32:
            continue
        ui.set_capturing(True)
        started = time.perf_counter()
        ui.pattern_progress(0, len(patterns))
        folder = session / ('capture_' + datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
        folder.mkdir()
        if 'usb' in active:
            (folder / 'usb').mkdir()
        view = {'folder': folder.name, 'cameras': dict.fromkeys(active, 'capturing')}
        if motion_record is not None:
            view['pose'] = motion_record
        manifest['views'].append(view)
        save_session()
        pipeline = None
        try:
            for key, frame in board_frames.items():
                save_frame((folder / 'usb' if key == 'usb' else folder) / 'board.png', frame)
            overlap = (resolve_overlap(exposure_seconds * 1e6, gain_db, timing_profile)
                       if project and hik_triggered and set(active) == {'hik'} else None)
            pipeline = overlapped_projection(camera, patterns, exposure_seconds * 1e6, ui, project, *overlap) if overlap else None
            if pipeline is not None:
                view['projection_timing'] = {'settle_seconds': overlap[0], 'period_seconds': overlap[1]}
                ui.log(f'USB 投影单海康标定：{overlap[1]*1000:.0f} ms 投图周期，{overlap[0]*1000:.0f} ms 后触发。')
            for index, pattern in enumerate(patterns):
                if pipeline is None:
                    show_pattern(pattern, 0, ui, project=project)
                switched_at = time.perf_counter()
                if 'usb' in active:
                    try:
                        wait_until(switched_at + (M8_SETTLE if project else PROJECTOR_SETTLE_SECONDS)
                                   + usb_settings['exposure_us'] / 1e6, ui)
                        usb_result = read_usb(defer=True)
                    except CaptureInterrupted:
                        raise
                    except Exception as exc:
                        drop_camera('usb', exc, view)
                for key, read in tuple(active.items()):
                    try:
                        if key == 'hik':
                            if pipeline is None:
                                wait_until(switched_at + hik_hold, ui)
                                frame = read()
                            else:
                                frame, _ = next(pipeline)
                        else:
                            frame = usb_result()[0]
                    except CaptureInterrupted:
                        raise
                    except Exception as exc:
                        drop_camera(key, exc, view)
                        continue
                    dest = folder / 'usb' if key == 'usb' else folder
                    save_frame(dest / f'graycode_{index:02d}.png', frame)
                    if key == 'hik':
                        ui.show_frame(frame)
                ui.pattern_progress(index + 1, len(patterns))
            for key in active:
                view['cameras'][key] = 'complete'
            if 'usb' in active and 'usb' not in board_frames:
                # Retain the white/black references for decoding even if white
                # clips the checkerboard in the color camera.
                try:
                    board_light = np.full_like(patterns[-2], COLOR_CALIBRATION_BOARD_LEVEL)
                    show_pattern(board_light, (M8_SETTLE if project else PROJECTOR_SETTLE_SECONDS)
                                 + usb_settings['exposure_us'] / 1e6, ui, project=project)
                    save_frame(folder / 'usb' / 'board.png', active['usb']())
                except CaptureInterrupted:
                    raise
                except Exception as exc:
                    ui.log(f'FHD C3 灰场标定板图未保存，将使用全白参考图检测角点：{exc}')
            ui.log(f"{folder.name} 采集完成（{time.perf_counter() - started:.1f} 秒）：" +
                   '、'.join(CAMERA_NAMES[key] for key in active))
            completed += 1
            show_pattern(patterns[-2], WAIT_SECONDS, ui, project=project)
        finally:
            if pipeline is not None:
                pipeline.close()
            view['elapsed_seconds'] = time.perf_counter() - started
            for key, status in view['cameras'].items():
                if status == 'capturing':
                    view['cameras'][key] = 'incomplete'
            save_session()
            ui.set_capturing(False)
    if calibration_motion is not None and not ui.cancelled():
        ui.log(f'自动标定采集完成：成功 {completed} 组，跳过 {len(manifest["skipped_poses"])} 个姿态。')
        if completed < 3:
            raise RuntimeError('可用姿态不足 3 组。请检查棋盘格规格、画面和曝光后重试。')


def main(mode='calibration', nominal_step_degrees=None, auto_turntable=None, exposure_us=None, gain_db=None, auto_exposure=False, ui=None,
         read_texture_frame=None, read_calibration_frame=None, projection_backend='hdmi', timing_profile=None,
         calibration_motion=None, board_detector=None):
    print = ui.log if ui else builtins.print
    # The dashboard is system-DPI-aware. Query projector coordinates in physical
    # pixels even when the projector has a different Windows scaling factor.
    set_thread_dpi = getattr(ctypes.windll.user32, 'SetThreadDpiAwarenessContext', None)
    previous_thread_dpi = None
    if set_thread_dpi:
        set_thread_dpi.argtypes = [ctypes.c_void_p]
        set_thread_dpi.restype = ctypes.c_void_p
        previous_thread_dpi = set_thread_dpi(ctypes.c_void_p(-4))
    if mode not in ('calibration', 'object', 'timing'):
        raise ValueError('Unknown capture mode')
    test_once = mode == 'calibration' and '--test-once' in sys.argv
    project = UsbProjector() if projection_backend == 'm8_usb' else None
    if project:
        w, h = M8_SIZE
        print(f'投影方式：澳典 M8 USB 本机投影，{w}×{h}。')
    else:
        screens = monitors()
        if len(screens) != 2:
            raise RuntimeError(f'Need exactly two extended displays; found {len(screens)}.')
        x, y, w, h = screens[1]
        print(f'HDMI 投影：{w}×{h}，坐标 ({x},{y})。')
    gray = cv2.structured_light_GrayCodePattern.create(w, h)
    ok, patterns = gray.generate()
    if not ok:
        raise RuntimeError('Could not generate Gray code patterns')
    patterns = list(patterns) + [np.full((h, w), 255, np.uint8), np.zeros((h, w), np.uint8)]
    preview_window = ('Object scan - SPACE capture, Q quit' if mode == 'object'
                      else 'Calibration preview - SPACE capture, Q quit')
    print(f'{len(patterns)} patterns per pose.' + (' Use the dashboard buttons to capture and stop.' if ui else ' SPACE: capture, E: exposure x2, D: exposure /2, Q: quit.'), flush=True)
    dual_capable_calibration = mode == 'calibration' and read_calibration_frame is not None
    cam = None
    initialized = created = opened = grabbing = False
    saved_enums = {}
    session = None
    session_info = None
    try:
        if project:
            project.open()
            project.register(patterns, [*range(2, 44), 1, 0])
        else:
            cv2.namedWindow('Projector', cv2.WINDOW_NORMAL)
            cv2.moveWindow('Projector', x, y)
            cv2.setWindowProperty('Projector', cv2.WND_PROP_FULLSCREEN, cv2.WINDOW_FULLSCREEN)
        show_pattern(patterns[-2], .5, ui, project=project)
        hik_error = None
        try:
            check(MvCamera.MV_CC_Initialize(), 'SDK initialization')
            initialized = True
            cam = MvCamera()
            devices = MV_CC_DEVICE_INFO_LIST()
            check(MvCamera.MV_CC_EnumDevices(MV_USB_DEVICE if ui else (MV_USB_DEVICE | MV_GIGE_DEVICE), devices), 'Enumerating cameras')
            if devices.nDeviceNum != 1:
                raise RuntimeError(f'Expected one camera, found {devices.nDeviceNum}')
            check(cam.MV_CC_CreateHandle(cast(devices.pDeviceInfo[0], POINTER(MV_CC_DEVICE_INFO)).contents), 'Create handle')
            created = True
            check(cam.MV_CC_OpenDevice(MV_ACCESS_Exclusive, 0), 'Open camera; close preview or MVS first')
            opened = True
            for name in ('TriggerMode', 'ExposureAuto', 'GainAuto'):
                value = MVCC_ENUMVALUE()
                code = cam.MV_CC_GetEnumValue(name, value)
                if code == 0:
                    saved_enums[name] = value.nCurValue
                    check(cam.MV_CC_SetEnumValue(name, 0), f'Set {name} off')
                elif (name == 'ExposureAuto' and (exposure_us is not None or auto_exposure)) or (name == 'GainAuto' and gain_db is not None):
                    check(code, f'Read {name}')
            if exposure_us is not None and not auto_exposure:
                set_float_parameter(cam, 'ExposureTime', exposure_us)
            if gain_db is not None:
                set_float_parameter(cam, 'Gain', gain_db)
            check(cam.MV_CC_StartGrabbing(), 'Start grabbing')
            grabbing = True
            if auto_exposure:
                actual_exposure=run_auto_exposure_once(cam)
                print(f'自动曝光完成：{actual_exposure:.0f} 微秒（已锁定）；请检查亮度与高光。',flush=True)
                if ui is not None:ui.auto_exposure_result(actual_exposure)
                check(cam.MV_CC_ClearImageBuffer(), 'Clear buffer after auto exposure')
        except Exception as exc:
            if not dual_capable_calibration:
                raise
            hik_error = str(exc)
        hik_triggered = False
        if dual_capable_calibration or mode in ('object', 'timing'):
            if hik_error is None:
                try:
                    if 'TriggerMode' not in saved_enums:
                        raise RuntimeError('无法读取并恢复原触发模式')
                    source = MVCC_ENUMVALUE()
                    check(cam.MV_CC_GetEnumValue('TriggerSource', source), 'Read trigger source')
                    check(cam.MV_CC_StopGrabbing(), 'Stop continuous acquisition')
                    grabbing = False
                    check(cam.MV_CC_SetEnumValue('TriggerMode', MV_TRIGGER_MODE_ON), 'Enable software trigger mode')
                    saved_enums['TriggerSource'] = source.nCurValue
                    check(cam.MV_CC_SetEnumValue('TriggerSource', MV_TRIGGER_SOURCE_SOFTWARE), 'Select software trigger')
                    check(cam.MV_CC_StartGrabbing(), 'Start triggered acquisition')
                    grabbing = hik_triggered = True
                except Exception as exc:
                    print(f'海康无法启用软件触发，将尝试连续取流：{exc}')
                    if not grabbing:
                        try:
                            check(cam.MV_CC_SetEnumValue('TriggerMode', MV_TRIGGER_MODE_OFF), 'Restore continuous mode')
                            check(cam.MV_CC_StartGrabbing(), 'Restart continuous acquisition')
                            grabbing = True
                        except Exception as fallback_error:
                            if not dual_capable_calibration:
                                raise
                            hik_error = str(fallback_error)
        if mode == 'timing':
            if not project or not hik_triggered:
                raise RuntimeError('时序实测需要澳典 M8 USB 和海康软件触发')
            from projection_timing import verify_timing
            measured_exposure = MVCC_FLOATVALUE()
            measured_gain = MVCC_FLOATVALUE()
            check(cam.MV_CC_GetFloatValue('ExposureTime', measured_exposure), 'Read locked exposure')
            check(cam.MV_CC_GetFloatValue('Gain', measured_gain), 'Read locked gain')
            current_exposure, current_gain = float(measured_exposure.fCurValue), float(measured_gain.fCurValue)
            try:
                profile = verify_timing(cam, patterns, project, ui, current_exposure, current_gain)
            except RuntimeError:
                ui.timing_result({'exposure_us': current_exposure, 'gain_db': current_gain, 'passed': False})
                raise
            ui.timing_result(profile)
            return
        if dual_capable_calibration:
            collect_calibration(patterns, (w, h), cam if hik_error is None else None,
                                hik_error, read_calibration_frame, ui, hik_triggered, project=project,
                                timing_profile=timing_profile, calibration_motion=calibration_motion,
                                board_detector=board_detector)
            return
        pattern_settle = (M8_SETTLE if hik_triggered else HIK_CALIBRATION_FALLBACK_SETTLE_SECONDS) if project else (
            HIK_AUTOMATIC_SCAN_SETTLE_SECONDS if mode == 'object' else PROJECTOR_SETTLE_SECONDS)
        discard_frames = 2 if mode == 'object' and not hik_triggered else 1
        if hik_triggered:
            timing_policy = 'projector settle, then software-trigger a new exposure'
        else:
            timing_policy = f'settle margin plus exposure, clear buffer, discard {discard_frames}, save next'

        def preview_frame():
            return capture_triggered_hik_frame(cam, ui) if hik_triggered else get_frame(cam)
        if ui is None:
            cv2.namedWindow(preview_window, cv2.WINDOW_NORMAL)
        if mode == 'object':
            base = OUT.parent / 'object_scans'
            base.mkdir(parents=True, exist_ok=True)
            session = base / ('scan_' + datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
            session.mkdir()
            session_info = {'mode': 'manual_turntable', 'created': datetime.now().isoformat(timespec='seconds'),
                            'projector_pixels': [w, h], 'pattern_count': len(patterns), 'projection_backend': projection_backend,
                            'projector_settle_margin_seconds': pattern_settle, 'timing_policy': timing_policy, 'nominal_step_degrees': nominal_step_degrees,
                            'angle_measurement': 'nominal, commanded; not measured' if auto_turntable else ('nominal, manually entered; not measured' if nominal_step_degrees is not None else 'not recorded'), 'views': []}
            if auto_turntable:
                session_info['mode'] = 'automatic_turntable'
                session_info['turntable'] = auto_turntable.settings()
            print('Object scan folder:', session, flush=True)
            print(('自动采集即将开始。' if auto_turntable else '请通过操作台按钮采集视角。') if ui else ('SPACE: start automatic scan; Q: quit.' if auto_turntable else 'SPACE: capture one stationary view. Rotate manually only after Capture complete.'), flush=True)
        if mode == 'calibration':
            OUT.mkdir(parents=True, exist_ok=True)
            session = OUT / ('calibration_' + datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
            session.mkdir()
            (session / 'session.json').write_text(json.dumps({'mode':'calibration','created':datetime.now().isoformat(timespec='seconds'),'projector_pixels':[w,h],'pattern_count':len(patterns)},ensure_ascii=False,indent=2),encoding='utf8')
            print('Calibration session folder:', session, flush=True)
        auto_started = False
        while True:
            img = preview_frame()
            scale = min(1., 1200/img.shape[1], 800/img.shape[0])
            view = cv2.resize(img, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
            if ui is not None:
                ui.show_frame(img)
                cv2.waitKey(1)  # Dispatch projector events on this thread.
                key = 27 if ui.cancelled() else (32 if auto_started else ui.poll_key())
            else:
                cv2.imshow(preview_window, view)
                key = 32 if (test_once or auto_started) else cv2.waitKey(1) & 255
            if key in (27, ord('q'), ord('Q')):
                break
            if key in (ord('e'), ord('E'), ord('d'), ord('D')):
                current = MVCC_FLOATVALUE()
                check(cam.MV_CC_GetFloatValue('ExposureTime', current), 'Read exposure')
                factor = 2.0 if key in (ord('e'), ord('E')) else 0.5
                target = max(current.fMin, min(current.fMax, current.fCurValue * factor))
                check(cam.MV_CC_SetFloatValue('ExposureTime', target), 'Set exposure')
                print(f'Exposure time: {target:.0f} us', flush=True)
                continue
            if key != 32:
                continue
            if ui is not None:
                ui.set_capturing(True)
            if auto_turntable:
                if not auto_started and hasattr(auto_turntable, 'prepare'):
                    auto_turntable.prepare()
                idle_before_capture = auto_turntable.check_idle()
                auto_started = True
            if mode == 'object':
                folder = session / f"view_{len(session_info['views']):04d}"
                frameinfo = {'folder': folder.name, 'started': datetime.now().isoformat(timespec='seconds'),
                             'status': 'capturing', 'nominal_angle_degrees': (len(session_info['views']) * nominal_step_degrees if nominal_step_degrees is not None else None)}
                if auto_turntable:
                    frameinfo['turntable_before_capture'] = idle_before_capture
                    if 'nominal_yaw_degrees' in idle_before_capture:
                        frameinfo['nominal_angle_degrees'] = idle_before_capture['nominal_yaw_degrees']
                for parameter, field in [('ExposureTime', 'exposure_us'), ('Gain', 'gain_db')]:
                    value = MVCC_FLOATVALUE()
                    if cam.MV_CC_GetFloatValue(parameter, value) == 0:
                        frameinfo[field] = value.fCurValue
                session_info['views'].append(frameinfo)
            else:
                OUT.mkdir(parents=True, exist_ok=True)
                prefix = 'test_' if test_once else 'capture_'
                folder = session / (prefix + datetime.now().strftime('%Y%m%d_%H%M%S_%f'))
            folder.mkdir()
            if mode == 'object':
                (session / 'session.json').write_text(json.dumps(session_info, ensure_ascii=False, indent=2), encoding='utf-8')
            print('Capturing:', folder, flush=True)
            start = time.monotonic()
            if ui is not None:
                ui.pattern_progress(0, len(patterns))
            frame_times = []
            camera_rate = MVCC_FLOATVALUE()
            resulting_fps = float(camera_rate.fCurValue) if cam.MV_CC_GetFloatValue('ResultingFrameRate', camera_rate) == 0 else None
            exposure_value = MVCC_FLOATVALUE()
            check(cam.MV_CC_GetFloatValue('ExposureTime', exposure_value), 'Read locked exposure for synchronization')
            locked_exposure_us = float(exposure_value.fCurValue)
            overlap = (resolve_overlap(locked_exposure_us, frameinfo.get('gain_db', float('nan')), timing_profile)
                       if project and hik_triggered else None)
            pipeline = overlapped_projection(cam, patterns, locked_exposure_us, ui, project, *overlap) if overlap else None
            view_settle = overlap[0] if overlap else pattern_settle
            view_timing_policy = (f'M8 USB overlap, {overlap[1] * 1000:.0f} ms minimum period, '
                                  f'{view_settle * 1000:.0f} ms before trigger') if overlap else timing_policy
            if pipeline:
                print(f'图案时序：USB 投图周期至少 {overlap[1] * 1000:.0f} ms，{view_settle * 1000:.0f} ms 后触发，'
                      f'海康曝光 {locked_exposure_us / 1000:.1f} ms。', flush=True)
            elif hik_triggered:
                print(f'图案时序：投影等待 {pattern_settle * 1000:.0f} ms，再触发海康曝光 {locked_exposure_us / 1000:.1f} ms。', flush=True)
            else:
                print(f'图案时序：投影稳定余量 {pattern_settle * 1000:.0f} ms ＋ 曝光 {locked_exposure_us / 1000:.1f} ms，再清缓存并丢弃 {discard_frames} 帧。', flush=True)
            pending = deque()
            with (closing(pipeline) if pipeline else nullcontext()), ThreadPoolExecutor(max_workers=2) as writer:
                for i, pattern in enumerate(patterns):
                    if ui is not None and ui.cancelled():
                        if mode == 'object':
                            frameinfo['status']='interrupted'
                            (session / 'session.json').write_text(json.dumps(session_info, ensure_ascii=False, indent=2), encoding='utf-8')
                        else:
                            (folder / 'interrupted.json').write_text(json.dumps({'status':'interrupted','saved_frames':i}), encoding='utf-8')
                        raise CaptureInterrupted('用户停止；不完整的一组已标记为中断')
                    try:
                        if pipeline:
                            img, timings = next(pipeline)
                        else:
                            img, timings = capture_projected_pattern(cam, pattern, locked_exposure_us, ui=ui,
                                                                     settle_seconds=pattern_settle, software_trigger=hik_triggered,
                                                                     discard_frames=discard_frames, project=project)
                    except Exception:
                        if mode == 'object':
                            frameinfo['status']='interrupted'
                            (session / 'session.json').write_text(json.dumps(session_info, ensure_ascii=False, indent=2), encoding='utf-8')
                        else:
                            (folder / 'interrupted.json').write_text(json.dumps({'status':'interrupted','saved_frames':i}), encoding='utf-8')
                        raise
                    timings['frame'] = i
                    tick = time.perf_counter()
                    if ui is None:
                        preview = cv2.resize(img, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
                        cv2.imshow(preview_window, preview)
                    else:
                        ui.show_frame(img)
                    if not pipeline:
                        cv2.waitKey(1)
                    timings['preview_seconds'] = time.perf_counter() - tick
                    tick = time.perf_counter()
                    pending.append((writer.submit(save_frame, folder / f'graycode_{i:02d}.png', img), timings))
                    if len(pending) >= 4:
                        future, saved_timing = pending.popleft()
                        saved_timing['background_save'] = future.result()
                    timings['writer_queue_wait_seconds'] = time.perf_counter() - tick
                    frame_times.append(timings)
                    if ui is not None:
                        ui.pattern_progress(i + 1, len(patterns))
                    elif sys.stdout.isatty():
                        print(f'\r图案采集 {i+1}/{len(patterns)}', end='\n' if i + 1 == len(patterns) else '', flush=True)
                tick = time.perf_counter()
                while pending:
                    future, saved_timing = pending.popleft()
                    saved_timing['background_save'] = future.result()
                final_writer_wait = time.perf_counter() - tick
            if mode == 'object':
                if read_texture_frame is not None:
                    texture_started = time.perf_counter()
                    try:
                        if ui is not None and ui.cancelled():
                            raise CaptureInterrupted('用户停止彩色纹理采集')
                        texture = capture_texture(folder, (h, w), read_texture_frame, project=project, ui=ui)
                        print(f"彩色纹理：灰度 {texture['selected_gray_level']}，已保存 {texture['file']}。")
                    except CaptureInterrupted:
                        texture = {'status': 'interrupted'}
                    except Exception as exc:
                        texture = {'status': 'unavailable', 'error': str(exc)}
                        print(f'彩色纹理未完成：{exc}。该视角的海康结构光图像已保存。')
                    texture['elapsed_seconds'] = time.perf_counter() - texture_started
                    frameinfo['texture'] = texture
                frameinfo['status'] = 'complete'
                frameinfo['finished'] = datetime.now().isoformat(timespec='seconds')
                (session / 'session.json').write_text(json.dumps(session_info, ensure_ascii=False, indent=2), encoding='utf-8')
            show_pattern(patterns[-2], WAIT_SECONDS, ui, project=project)
            if not hik_triggered:
                check(cam.MV_CC_ClearImageBuffer(), 'Clear camera buffer')
                get_frame(cam)
            elapsed = time.monotonic() - start
            acquired_frames = [sample for t in frame_times
                               for sample in (t.get('discarded_frame'), t['saved_frame']) if sample is not None]
            totals = {
                'projection_display_wait_seconds': sum(t['projection_display_wait_seconds'] for t in frame_times),
                'buffer_clear_seconds': sum(t['clear_buffer_seconds'] for t in frame_times),
                'camera_buffer_wait_seconds': sum(sample['buffer_wait_seconds'] for sample in acquired_frames),
                'frame_conversion_seconds': sum(sample['conversion_and_release_seconds'] for sample in acquired_frames),
                'preview_seconds': sum(t['preview_seconds'] for t in frame_times),
                'writer_queue_wait_seconds': sum(t['writer_queue_wait_seconds'] for t in frame_times),
                'final_writer_wait_seconds': final_writer_wait,
                'background_encode_seconds_sum': sum(t['background_save']['encode_seconds'] for t in frame_times),
                'background_disk_write_seconds_sum': sum(t['background_save']['write_seconds'] for t in frame_times),
            }
            report = {'total_seconds': elapsed, 'frame_count': len(frame_times), 'exposure_us': locked_exposure_us, 'projector_settle_margin_seconds': view_settle,
                      'timing_policy': view_timing_policy, 'projection_backend': projection_backend,
                      'projection_period_seconds': overlap[1] if overlap else None, 'resulting_fps_reported_at_start': resulting_fps,
                      'totals': totals, 'frames': frame_times,
                      'note': 'Background encode/write run concurrently; their sums overlap capture time and must not be added to wall time. Total includes final projector reset.'}
            if mode == 'object' and 'texture' in frameinfo:
                report['texture_seconds'] = frameinfo['texture']['elapsed_seconds']
            (folder / 'timing.json').write_text(json.dumps(report, ensure_ascii=False, indent=2), encoding='utf-8')
            if mode == 'object':
                frameinfo['timing_file'] = folder.name + '/timing.json'
                (session / 'session.json').write_text(json.dumps(session_info, ensure_ascii=False, indent=2), encoding='utf-8')
                if ui is not None and hasattr(ui, 'view_complete'):
                    ui.view_complete(folder)
            print(f'Capture complete in {elapsed:.2f} s. Timing: {folder / "timing.json"}', flush=True)
            print(f"Projection wait: {totals['projection_display_wait_seconds']:.2f}s; camera wait: {totals['camera_buffer_wait_seconds']:.2f}s; "
                  f"conversion: {totals['frame_conversion_seconds']:.2f}s; preview: {totals['preview_seconds']:.2f}s; "
                  f"waiting for saves: {totals['writer_queue_wait_seconds'] + final_writer_wait:.2f}s. "
                  f"Encode+write worker time (overlapping): {totals['background_encode_seconds_sum'] + totals['background_disk_write_seconds_sum']:.2f}s.", flush=True)
            if ui is not None and ui.cancelled():
                raise CaptureInterrupted('用户停止')
            if auto_turntable:
                if len(session_info['views']) >= auto_turntable.views:
                    print('Automatic scan complete.', flush=True)
                    break
                print('Rotating turntable; press Q in preview to stop.', flush=True)
                frameinfo['turn_after_capture'] = {'status': 'commanding'}
                (session / 'session.json').write_text(json.dumps(session_info, ensure_ascii=False, indent=2), encoding='utf-8')
                try:
                    if not hik_triggered:
                        check(cam.MV_CC_StopGrabbing(), 'Stop continuous acquisition before rotation')
                        grabbing = False
                    movement = auto_turntable.move_and_wait(lambda: (ui.cancelled() if ui is not None else (cv2.waitKey(10) & 255) in (27, ord('q'), ord('Q'))))
                    if not hik_triggered:
                        check(cam.MV_CC_StartGrabbing(), 'Restart acquisition after turntable settles')
                        grabbing = True
                    frameinfo['turn_after_capture'].update(status='completed_reported_by_controller', **movement)
                    print(f"转台报告到位，已等待 {movement['settle_wait_seconds']:.2f} 秒。", flush=True)
                except Exception as exc:
                    frameinfo['turn_after_capture'].update(status='failed_or_unknown', error=str(exc))
                    (session / 'session.json').write_text(json.dumps(session_info, ensure_ascii=False, indent=2), encoding='utf-8')
                    raise
                (session / 'session.json').write_text(json.dumps(session_info, ensure_ascii=False, indent=2), encoding='utf-8')
            else:
                print('请移动物体或标定板，摆稳后点击采集当前视角。' if ui else 'Move the object/board, then press SPACE again.', flush=True)
                if ui is not None:ui.set_capturing(False)
            if test_once:
                break
    finally:
        if session_info is not None and session_info['views'] and session_info['views'][-1]['status'] == 'capturing':
            session_info['views'][-1]['status'] = 'incomplete'
            (session / 'session.json').write_text(json.dumps(session_info, ensure_ascii=False, indent=2), encoding='utf-8')
        if grabbing:
            cam.MV_CC_StopGrabbing()
        if opened:
            if 'TriggerSource' in saved_enums:
                cam.MV_CC_SetEnumValue('TriggerMode', MV_TRIGGER_MODE_ON)
                cam.MV_CC_SetEnumValue('TriggerSource', saved_enums.pop('TriggerSource'))
            for name, value in saved_enums.items():
                cam.MV_CC_SetEnumValue(name, value)
            cam.MV_CC_CloseDevice()
        if created:
            cam.MV_CC_DestroyHandle()
        if initialized:
            MvCamera.MV_CC_Finalize()
        cv2.destroyAllWindows()
        if set_thread_dpi and previous_thread_dpi:
            set_thread_dpi(previous_thread_dpi)
        if project:
            project.close()


if __name__ == '__main__':
    try:
        parser = argparse.ArgumentParser()
        parser.add_argument('--test-once', action='store_true')
        parser.add_argument('--auto-exposure', action='store_true')
        parser.add_argument('--exposure-us', type=float)
        parser.add_argument('--gain-db', type=float)
        args = parser.parse_args()
        main(exposure_us=args.exposure_us, gain_db=args.gain_db, auto_exposure=args.auto_exposure)
    except Exception as exc:
        print('Error:', exc, flush=True)
        sys.exit(1)
