"""Measure a timing profile using camera frames kept only in memory."""
import time

import numpy as np

from calibration_capture import capture_projected_pattern, overlapped_projection


def verify_timing(camera, patterns, projector, ui, exposure_us, gain_db):
    # 保留扫描的图案顺序。短测覆盖粗条纹和两个方向的最细条纹。
    quick_indices = [0, 1, 20, 21, 40, 41, 42, 43]
    full_indices = list(range(len(patterns)))
    ui.log(f'时序实测：海康锁定曝光 {exposure_us / 1000:.2f} ms，增益 {gain_db:.2f} dB。请保持物体和转台静止。')

    def grab(indices, timing=None):
        ui.pattern_progress(0, len(indices))
        started = time.perf_counter()
        selected = [patterns[i] for i in indices]
        if timing is None:
            captures = (capture_projected_pattern(camera, pattern, exposure_us, ui=ui,
                                                  settle_seconds=.300, software_trigger=True, project=projector)
                        for pattern in selected)
        else:
            captures = overlapped_projection(camera, selected, exposure_us, ui, projector, *timing)
        frames = {}
        try:
            for count, (img, _) in enumerate(captures, start=1):
                # 全幅海康图像完成正常读出，仅抽样部分像素用于内存对照。
                frames[indices[count - 1]] = img[::4, ::4].astype(np.float32)
                ui.pattern_progress(count, len(indices))
                if count in (1, len(indices)):
                    ui.show_frame(img)
        finally:
            captures.close()
        return frames, time.perf_counter() - started

    ui.log('正在拍摄完整参考序列：每张切图后等待 300 ms。')
    reference, _ = grab(full_indices)
    white, black = reference[42], reference[43]
    span = white - black
    valid = (span >= 12) & (white < 250)
    if np.count_nonzero(valid) < 300:
        raise RuntimeError('时序实测缺少有效亮暗参考，请让投影覆盖静止的浅色漫反射目标')
    bit_data = {}
    for index in range(0, 42, 2):
        diff = reference[index] - reference[index + 1]
        mask = valid & (np.abs(diff) >= 12)
        if np.count_nonzero(mask) < 300:
            raise RuntimeError(f'参考图案 {index}/{index+1} 对比度不足，请检查照明与对焦后重测')
        bit_data[index] = (mask, diff[mask])

    def assess(frames):
        frame_failure = []
        for index, img in frames.items():
            error = np.abs(img[valid] - reference[index][valid]) / span[valid]
            if np.median(error) > .10 or np.mean(error <= .20) < .90:
                frame_failure.append(index)
        bits = [float(np.mean((frames[index][mask] - frames[index + 1][mask]) * known > 0))
                for index, (mask, known) in bit_data.items() if index in frames and index + 1 in frames]
        return not frame_failure and min(bits) >= .98, min(bits)

    exposure_gap = exposure_us / 1e6 + .015
    for settle, minimum_period in ((.100, .150), (.110, .165), (.120, .185), (.130, .200), (.150, .230), (.180, .270)):
        period = max(minimum_period, settle + exposure_gap)
        if period > .60:
            continue
        label = f'{period * 1000:.0f} ms 周期／{settle * 1000:.0f} ms 后触发'
        ui.log(f'短测 {label}。')
        short, _ = grab(quick_indices, (settle, period))
        if not assess(short)[0]:
            ui.log(f'{label} 未通过短测，测试下一档。')
            continue
        runs = []
        for repeat in range(2):
            ui.log(f'完整验证 {label}，第 {repeat + 1}/2 组。')
            frames, elapsed = grab(full_indices, (settle, period))
            passed, agreement = assess(frames)
            if not passed:
                ui.log(f'{label} 未通过完整验证，测试下一档。')
                break
            runs.append((elapsed, agreement))
        if len(runs) == 2:
            projector.show(patterns[-2])
            return {'exposure_us': exposure_us, 'gain_db': gain_db,
                    'period_seconds': period, 'settle_seconds': settle,
                    'verification_seconds': [run[0] for run in runs],
                    'minimum_bit_agreement': min(run[1] for run in runs)}
    raise RuntimeError('本轮候选全部未通过验证。请检查投影清晰度、亮度及场景稳定性')
