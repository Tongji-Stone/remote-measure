"""Capture an object using the wired Nano turntable."""

import argparse
import sys

from wired_gimbal import DEFAULT_INTERVAL_MS, INTERVALS_MS, ObjectMotion, WiredGimbal, usb_ports


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--port', help='USB serial port, e.g. COM4')
    parser.add_argument('--views', type=int, default=10)
    parser.add_argument('--interval-ms', type=int, choices=INTERVALS_MS, default=DEFAULT_INTERVAL_MS)
    parser.add_argument('--settle', type=float, default=1.0)
    parser.add_argument('--tilt', type=float, help='Optional fixed tilt command angle, 0–180°')
    parser.add_argument('--loop', action='store_true')
    parser.add_argument('--exposure-us', type=float)
    parser.add_argument('--gain-db', type=float)
    parser.add_argument('--projection', choices=('m8_usb', 'hdmi'), default='m8_usb')
    args = parser.parse_args()
    ports = usb_ports() if not args.port else []
    port = args.port or (ports[0] if len(ports) == 1 else None)
    if not port:
        parser.error('请用 --port 指定 Nano 的 USB 串口。')

    from calibration_capture import main as capture
    with WiredGimbal(port, args.interval_ms, args.settle) as gimbal:
        motion = ObjectMotion(gimbal, args.views, args.loop, args.tilt)
        print(f'{port} 已连接。预览窗口按空格开始，按 Q 停止。', flush=True)
        capture(mode='object', auto_turntable=motion, nominal_step_degrees=motion.nominal_step_degrees,
                exposure_us=args.exposure_us, gain_db=args.gain_db, projection_backend=args.projection)


if __name__ == '__main__':
    try:
        main()
    except Exception as exc:
        print(f'采集失败：{exc}', flush=True)
        sys.exit(1)
