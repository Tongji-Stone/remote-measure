"""Exclusive wired Nano control for camera/projector acquisition."""

import math
import queue
import threading
import time
from dataclasses import dataclass

STEPS_PER_REV = 4096
DEFAULT_INTERVAL_MS = 6
INTERVALS_MS = (4, 6, 8, 10, 12, 16)


class MotionError(RuntimeError):
    pass


class MotionCancelled(MotionError):
    pass


def usb_ports():
    from serial.tools import list_ports

    return [device.device for device in sorted(list_ports.comports())
            if device.vid is not None]


def yaw_degrees(steps):
    return steps * 360 / STEPS_PER_REV


def tilt_pulse(angle):
    if not math.isfinite(angle) or not 0 <= angle <= 180:
        raise ValueError('俯仰指令角必须为 0～180°。')
    return 500 + round(angle * 10)


@dataclass(frozen=True)
class Pose:
    yaw_steps: int
    tilt_degrees: float

    def record(self):
        return {'yaw_steps': self.yaw_steps, 'nominal_yaw_degrees': yaw_degrees(self.yaw_steps),
                'tilt_command_degrees': self.tilt_degrees, 'tilt_pulse_us': tilt_pulse(self.tilt_degrees)}


def calibration_poses(yaw_span, tilt_min, tilt_max, yaw_count, tilt_count):
    """Start at the center, then visit the remaining points row by row."""
    if not math.isfinite(yaw_span) or not 0 < yaw_span <= 150:
        raise ValueError('标定总旋转范围须大于 0° 且不超过 150°。')
    if yaw_count not in (3, 5, 7) or tilt_count not in (3, 5, 7):
        raise ValueError('每轴档数请选择 3、5 或 7。')
    tilt_pulse(tilt_min)
    tilt_pulse(tilt_max)
    if tilt_min >= tilt_max:
        raise ValueError('标定俯仰下限必须小于上限。')
    yaws = [round((i / (yaw_count - 1) - .5) * yaw_span / 360 * STEPS_PER_REV)
            for i in range(yaw_count)]
    pitches = [round(tilt_min + i * (tilt_max - tilt_min) / (tilt_count - 1), 1)
               for i in range(tilt_count)]
    if len(set(yaws)) != yaw_count or len(set(pitches)) != tilt_count:
        raise ValueError('标定姿态间隔太小，部分指令会重复。')
    center = Pose(0, pitches[tilt_count // 2])
    poses = [Pose(yaw, pitch) for row, pitch in enumerate(pitches)
             for yaw in (yaws if row % 2 == 0 else yaws[::-1])]
    return [center, *(pose for pose in poses if pose != center)]


class WiredGimbal:
    def __init__(self, port, interval_ms=DEFAULT_INTERVAL_MS, settle_seconds=1, cancelled=lambda: False):
        if not port:
            raise ValueError('请选择 Nano 的 USB 串口。')
        if interval_ms not in INTERVALS_MS or not math.isfinite(settle_seconds) or not 0 <= settle_seconds <= 30:
            raise ValueError('请选择有效转速，稳定等待时间须为 0～30 秒。')
        self.name = port
        self.interval_ms = interval_ms
        self.settle_seconds = settle_seconds
        self.cancelled = cancelled
        self.port = None
        self.closed = threading.Event()
        self.stop_ack = threading.Event()
        self.lines = queue.Queue()
        self.lock = threading.Lock()
        self.failure = None
        self.stopping = False
        self.hold = False
        self.yaw_steps = 0
        self.pitch_pulse = None

    def __enter__(self):
        from serial import Serial, SerialException

        if self.name not in usb_ports():
            raise MotionError(f'找不到 USB 串口 {self.name}，请检查 USB 线并刷新串口。')
        try:
            self.port = Serial(self.name, 9600, timeout=.08, write_timeout=.3)
        except (OSError, SerialException) as exc:
            raise MotionError(f'无法打开 {self.name}。如果三维网页控制台或串口监视器已连接，请先断开。{exc}') from exc
        self.reader = threading.Thread(target=self._read, daemon=True)
        self.reader.start()
        try:
            deadline = time.monotonic() + 6
            board = capability = False
            while time.monotonic() < deadline:
                self.check_health()
                self._send('?')
                self._send('?C')
                probe_end = min(deadline, time.monotonic() + .55)
                while time.monotonic() < probe_end:
                    self.check_health()
                    try:
                        line = self.lines.get(timeout=.08)
                    except queue.Empty:
                        continue
                    board |= line == 'STEPPER_TILT 3'
                    capability |= line == 'SCAN_HOLD 1'
                    if board and capability:
                        return self
            raise MotionError(f'{self.name} 未返回新版采集协议。请烧录支持持续俯仰的 Nano 固件。')
        except BaseException:
            self.__exit__()
            raise

    def __exit__(self, *_):
        if self.port is not None:
            try:
                self.stop()
                self.stop_ack.wait(.6)
            except OSError:
                pass
            finally:
                self.closed.set()
                self.reader.join(.4)
                self.port.close()
                self.port = None

    def _send(self, command):
        with self.lock:
            if self.stopping:
                raise MotionCancelled('采集已停止')
            self.port.write((command + '\n').encode('ascii'))

    def stop(self):
        with self.lock:
            if not self.stopping:
                self.stopping = True
                self.hold = False
                self.port.write(b'X\n')

    def _read(self):
        data = bytearray()
        next_keep = 0
        try:
            while not self.closed.is_set():
                if self.cancelled() and not self.stopping:
                    self.stop()
                now = time.monotonic()
                if self.hold and not self.stopping and now >= next_keep:
                    try:
                        self._send('J')
                    except MotionCancelled:
                        pass
                    next_keep = now + .35
                data.extend(self.port.read(64))
                while b'\n' in data:
                    line, _, data = data.partition(b'\n')
                    line = line.decode('ascii', 'replace').strip()
                    if line == 'STOPPED':
                        self.stop_ack.set()
                    elif line == 'HOLD_TIMEOUT':
                        self.failure = '俯仰保持已超时，此姿态的图像不可用。'
                    elif line.startswith(('DONE ', 'ERROR', 'STEPPER_TILT ', 'SCAN_HOLD ')):
                        self.lines.put(line)
        except (OSError, AttributeError) as exc:
            if not self.closed.is_set():
                self.failure = f'Nano 串口连接中断：{exc}'

    def check_health(self):
        if self.cancelled() or self.stopping:
            raise MotionCancelled('用户停止采集')
        if self.failure:
            raise MotionError(self.failure)

    def _await(self, expected, timeout, cancelled):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self.check_health()
            if cancelled():
                raise MotionCancelled('用户停止采集')
            try:
                line = self.lines.get(timeout=.08)
            except queue.Empty:
                continue
            if line == expected:
                return
            if line.startswith(('DONE ', 'ERROR')):
                raise MotionError(f'等待 {expected} 时收到异常回执：{line}')
        raise MotionError(f'等待 Nano 回执超时：{expected}')

    def settle(self, cancelled=lambda: False):
        start = time.monotonic()
        until = start + self.settle_seconds
        while time.monotonic() < until:
            self.check_health()
            if cancelled():
                raise MotionCancelled('用户停止采集')
            time.sleep(max(0, min(.05, until - time.monotonic())))
        self.check_health()
        return time.monotonic() - start

    def rotate_to(self, steps, cancelled=lambda: False):
        self.check_health()
        if cancelled():
            raise MotionCancelled('用户停止采集')
        delta = steps - self.yaw_steps
        if not delta:
            return
        if abs(delta) > STEPS_PER_REV:
            raise ValueError('单次旋转不能超过一圈。')
        self._send(f'S{delta:+d}:{self.interval_ms}')
        self._await(f'DONE STEP {delta}', abs(delta) * self.interval_ms / 1000 + 4, cancelled)
        self.yaw_steps = steps

    def point_tilt(self, angle):
        self.check_health()
        pulse = tilt_pulse(angle)
        self._send(f'P{pulse}')
        self._await(f'DONE TILT {pulse}', 4, lambda: False)
        self.pitch_pulse = pulse

    def hold_tilt(self, angle):
        self.check_health()
        pulse = tilt_pulse(angle)
        if pulse != self.pitch_pulse:
            self.hold = True
            self._send(f'L{pulse}')
            self._await(f'DONE TILT {pulse}', 7, lambda: False)
            self.pitch_pulse = pulse

    def settings(self):
        return {'controller': 'wired_nano', 'serial_port': self.name,
                'steps_per_revolution': STEPS_PER_REV, 'interval_ms': self.interval_ms,
                'settle_seconds': self.settle_seconds, 'angle_is_measured': False}


class ObjectMotion:
    def __init__(self, gimbal, views, loop=False, pitch=None):
        if not 1 <= views <= 128:
            raise ValueError('物体采集组数应为 1～128。')
        if pitch is not None:
            tilt_pulse(pitch)
        self.gimbal = gimbal
        self.pitch = pitch
        self.views = views + int(loop)
        self.positions = [round(index * STEPS_PER_REV / views) for index in range(self.views)]
        self.index = 0
        self.nominal_step_degrees = 360 / views

    def prepare(self):
        if self.pitch is not None:
            self.gimbal.hold_tilt(self.pitch)
            self.gimbal.settle()

    def check_idle(self):
        self.gimbal.check_health()
        return {'yaw_steps': self.gimbal.yaw_steps, 'nominal_yaw_degrees': yaw_degrees(self.gimbal.yaw_steps),
                'tilt_pulse_us': self.gimbal.pitch_pulse}

    def settings(self):
        return {**self.gimbal.settings(), 'views': self.views, 'view_yaw_steps': self.positions,
                'nominal_degrees_per_move': self.nominal_step_degrees,
                'tilt_command_degrees': self.pitch}

    def move_and_wait(self, cancelled=lambda: False):
        if cancelled():
            raise MotionCancelled('用户停止采集')
        start = time.monotonic()
        self.gimbal.rotate_to(self.positions[self.index + 1], cancelled)
        self.index += 1
        elapsed = time.monotonic() - start
        return {'controller_motion_seconds': elapsed, 'settle_wait_seconds': self.gimbal.settle(cancelled),
                **self.check_idle()}


class CalibrationMotion:
    def __init__(self, gimbal, poses):
        self.gimbal = gimbal
        self.poses = poses

    def settings(self):
        return {**self.gimbal.settings(), 'poses': [pose.record() for pose in self.poses]}

    def move_to(self, pose):
        start = time.monotonic()
        self.gimbal.hold_tilt(pose.tilt_degrees)
        self.gimbal.rotate_to(pose.yaw_steps)
        elapsed = time.monotonic() - start
        return {**pose.record(), 'controller_motion_seconds': elapsed,
                'settle_wait_seconds': self.gimbal.settle()}
