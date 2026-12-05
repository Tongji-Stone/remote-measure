"""Measure when a switched pattern is safe to expose, using the same Hikvision for both paths."""
import argparse
from contextlib import contextmanager
from datetime import datetime
import json
from pathlib import Path
import socket
import subprocess
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from calibration_capture import get_frame, monitors
from preview import (
    MvCamera, MV_CC_DEVICE_INFO_LIST, MV_CC_DEVICE_INFO, MV_USB_DEVICE,
    MV_ACCESS_Exclusive, MVCC_ENUMVALUE, MVCC_FLOATVALUE, MV_TRIGGER_SOURCE_SOFTWARE,
    cast, POINTER, check, cv2, np,
)

M8_INPUT = "/sys/devices/20072000.i2c/i2c-0/0-0020/panel_hdmi_in"


def adb_shell(*args):
    return subprocess.check_output(["adb", "-d", "shell", *args], text=True, timeout=8).strip()


@contextmanager
def m8_input_control():
    # 只用已验证的 M8 信号源节点；退出时恢复用户原先的物理输入。
    if adb_shell("getprop", "ro.product.device") != "rk3128_box":
        raise RuntimeError("Automatic input switching requires the tested M8 firmware")
    previous = adb_shell("cat", M8_INPUT)
    if previous not in ("0", "1"):
        raise RuntimeError(f"Unexpected M8 input value: {previous!r}")

    def switch(value):
        result = adb_shell(f"printf %s {value} > {M8_INPUT} && cat {M8_INPUT}")
        if result != value:
            raise RuntimeError(f"M8 input driver returned {result!r}, expected {value}")

    try:
        yield switch
    finally:
        switch(previous)


@contextmanager
def projector(method, args):
    if method == "usb":
        with socket.create_connection(("127.0.0.1", args.port), timeout=3) as connection:
            connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            with connection.makefile("rb") as replies:
                def display(index):
                    connection.sendall(f"SHOW {index}\n".encode("ascii"))
                    reply = replies.readline().decode("ascii").strip()
                    if reply != f"OK {index}":
                        raise RuntimeError(f"Projector replied: {reply!r}")
                yield display
        return

    screens = monitors()
    print("Windows monitors:", screens, flush=True)
    if not 0 <= args.monitor < len(screens) or len(screens) < 2:
        raise RuntimeError("Extend Windows onto the projector and select its monitor index")
    x, y, width, height = screens[args.monitor]
    if x <= 0 < x + width and y <= 0 < y + height:
        raise RuntimeError("The selected monitor contains the Windows desktop origin")
    window = "M8 optical timing test"
    if (width, height) != (1280, 720):
        raise RuntimeError("Set the HDMI output to 1280x720 to compare identical patterns")
    ok, codes = cv2.structured_light_GrayCodePattern.create(width, height).generate()
    if not ok:
        raise RuntimeError("OpenCV Gray-code generation failed")
    images = [np.zeros((height, width), np.uint8), np.full((height, width), 255, np.uint8), *codes]
    cv2.namedWindow(window, cv2.WINDOW_NORMAL)
    try:
        cv2.moveWindow(window, x, y)
        cv2.setWindowProperty(window, cv2.WND_PROP_FULLSCREEN, cv2.WINDOW_FULLSCREEN)

        def display(index):
            cv2.imshow(window, images[index])
            cv2.waitKey(1)
        yield display
    finally:
        cv2.destroyWindow(window)


@contextmanager
def hik_camera(exposure):
    camera = MvCamera()
    created = opened = grabbing = False
    enums = {}
    exposure_before = None
    check(MvCamera.MV_CC_Initialize(), "Initialize Hikvision")
    try:
        devices = MV_CC_DEVICE_INFO_LIST()
        check(MvCamera.MV_CC_EnumDevices(MV_USB_DEVICE, devices), "Enumerate camera")
        if devices.nDeviceNum != 1:
            raise RuntimeError(f"Expected one Hikvision USB camera, found {devices.nDeviceNum}")
        device = cast(devices.pDeviceInfo[0], POINTER(MV_CC_DEVICE_INFO)).contents
        check(camera.MV_CC_CreateHandle(device), "Create camera handle")
        created = True
        check(camera.MV_CC_OpenDevice(MV_ACCESS_Exclusive, 0), "Open camera (stop other Hikvision previews first)")
        opened = True
        for name in ("TriggerMode", "TriggerSource", "ExposureAuto", "GainAuto"):
            node = MVCC_ENUMVALUE()
            check(camera.MV_CC_GetEnumValue(name, node), f"Read {name}")
            enums[name] = node.nCurValue
        node = MVCC_FLOATVALUE()
        check(camera.MV_CC_GetFloatValue("ExposureTime", node), "Read exposure")
        exposure_before = node.fCurValue
        check(camera.MV_CC_SetEnumValue("TriggerMode", 0), "Set TriggerMode off")
        check(camera.MV_CC_SetEnumValue("TriggerSource", MV_TRIGGER_SOURCE_SOFTWARE), "Select software trigger")
        check(camera.MV_CC_SetEnumValue("ExposureAuto", 0), "Lock exposure mode")
        check(camera.MV_CC_SetEnumValue("GainAuto", 0), "Lock gain mode")
        check(camera.MV_CC_SetFloatValue("ExposureTime", exposure), "Set exposure")
        check(camera.MV_CC_SetEnumValue("TriggerMode", 1), "Enable software trigger")
        check(camera.MV_CC_GetFloatValue("Gain", node), "Read gain")
        gain = float(node.fCurValue)
        check(camera.MV_CC_StartGrabbing(), "Start grabbing")
        grabbing = True
        yield camera, gain
    finally:
        if grabbing:
            camera.MV_CC_StopGrabbing()
        if opened:
            if "TriggerMode" in enums:
                camera.MV_CC_SetEnumValue("TriggerMode", 0)
            if exposure_before is not None:
                camera.MV_CC_SetFloatValue("ExposureTime", exposure_before)
            for name in ("TriggerSource", "ExposureAuto", "GainAuto", "TriggerMode"):
                if name in enums:
                    camera.MV_CC_SetEnumValue(name, enums[name])
            camera.MV_CC_CloseDevice()
        if created:
            camera.MV_CC_DestroyHandle()
        MvCamera.MV_CC_Finalize()


def wait_until(deadline):
    while (remaining := deadline - time.perf_counter()) > 0:
        time.sleep(remaining)


def frame(camera, deadline):
    wait_until(deadline)
    check(camera.MV_CC_ClearImageBuffer(), "Clear Hikvision buffer")
    triggered = time.perf_counter()
    check(camera.MV_CC_SetCommandValue("TriggerSoftware"), "Trigger Hikvision exposure")
    timings = {}
    # Thin the sampled grid after grabbing so the sensor runs at the normal capture settings.
    image = get_frame(camera, timings)[::4, ::4].astype(np.float32)
    return image, triggered, timings


def settled(row):
    return row["median_error"] <= .10 and row["fraction_within_20_percent"] >= .90


def sample(camera, display, args, pair, record):
    refs = []
    for index in pair:
        display(index)
        time.sleep(0.45)
        refs.append(np.median([frame(camera, 0)[0] for _ in range(3)], axis=0))
    delta = refs[1] - refs[0]
    mask = (np.abs(delta) >= 12) & (np.maximum(*refs) < 250)
    count = int(mask.sum())
    if count < 300:
        raise RuntimeError(f"Only {count} usable optical pixels for {pair}. Check input source, lighting and camera view.")
    start, change = refs[0][mask], delta[mask]
    print(f"Patterns {pair}: {count} usable pixels, median difference {np.median(np.abs(change)):.1f}", flush=True)
    rows = []
    test = {"patterns": pair, "usable_pixels": count, "rows": rows}
    record(test)
    for delay in args.delays:
        for attempt in range(args.pairs * 2):
            target = attempt % 2
            display(pair[1 - target])
            time.sleep(0.31)
            sent = time.perf_counter()
            display(pair[target])
            submitted = time.perf_counter()
            image, triggered, timing = frame(camera, sent + delay / 1000)
            progress = (image[mask] - start) / change
            error = np.abs(progress - target)
            rows.append({
                "delay_ms": delay, "target": pair[target],
                "submission_ms": (submitted - sent) * 1000, "capture_call_ms": (triggered - sent) * 1000,
                "trigger_frame_number": timing["camera_frame_number"],
                "median_error": float(np.median(error)),
                "fraction_within_20_percent": float(np.mean(error <= .20)),
            })
            record(test)
        passed = sum(settled(row) for row in rows[-2 * args.pairs:])
        print(f"{delay:3} ms: {passed}/{2 * args.pairs} frames settled", flush=True)


def summarize(results, delays, attempts):
    counts = []
    for delay in sorted(set(delays)):
        groups = [[row for row in test["rows"] if row["delay_ms"] == delay] for test in results["tests"]]
        if any(len(rows) != attempts for rows in groups):
            raise RuntimeError("Incomplete capture data for delay summary")
        counts.append({
            "target_delay_ms": delay,
            "frames": sum(map(len, groups)),
            "settled": sum(settled(row) for rows in groups for row in rows),
        })
    reliable_from = None
    for count in reversed(counts):
        if count["settled"] != count["frames"]:
            break
        reliable_from = count["target_delay_ms"]
    return {"counts": counts, "all_frames_settled_from_ms": reliable_from}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("method", choices=("usb", "hdmi", "compare"))
    parser.add_argument("--port", type=int, default=18765)
    parser.add_argument("--monitor", type=int, default=1)
    parser.add_argument("--exposure-us", type=float, default=50000)
    parser.add_argument("--pairs", type=int, default=4)
    parser.add_argument("--delays", type=int, nargs="+", default=[0, 17, 33, 50, 67, 83, 100, 125, 150, 200])
    parser.add_argument("--stripes", action="store_true", help="also compare a complementary Gray-code pair")
    args = parser.parse_args()
    if args.pairs < 1 or args.exposure_us <= 0 or min(args.delays) < 0 or len(set(args.delays)) != len(args.delays):
        parser.error("Invalid exposure, count, or delay")
    path = Path(__file__).resolve().parents[3] / "data" / "sync_tests" / "m8_android"
    path.mkdir(parents=True, exist_ok=True)
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    with hik_camera(args.exposure_us) as (camera, gain):
        if args.method != "compare":
            run_method(args.method, args, camera, gain, path, stamp)
        else:
            with m8_input_control() as switch:
                switch("1")
                time.sleep(2)
                hdmi = run_method("hdmi", args, camera, gain, path, stamp)
                switch("0")
                adb_shell("am", "start", "-W", "-n", "org.structuredlight.projector/.PatternActivity")
                time.sleep(2)
                usb = run_method("usb", args, camera, gain, path, stamp)
            output = path / f"comparison_{stamp}.json"
            output.write_text(json.dumps({"hdmi": hdmi, "usb": usb}, indent=2), encoding="utf-8")
            print(output, flush=True)


def run_method(method, args, camera, gain, path, stamp):
    output = path / f"{method}_{stamp}.json"
    results = {"method": method, "exposure_us": args.exposure_us, "gain_db": gain, "tests": []}

    def record(test):
        if not results["tests"] or results["tests"][-1] is not test:
            results["tests"].append(test)
        partial = output.with_suffix(".tmp")
        partial.write_text(json.dumps(results, indent=2), encoding="utf-8")
        partial.replace(output)

    with projector(method, args) as display:
        for pair in ([(0, 1), (10, 11)] if args.stripes else [(0, 1)]):
            sample(camera, display, args, pair, record)
        display(0)
    results["summary"] = summarize(results, args.delays, 2 * args.pairs)
    record(results["tests"][-1])
    print(f"{method} stable from: {results['summary']['all_frames_settled_from_ms']} ms", flush=True)
    print(output, flush=True)
    return results["summary"]


if __name__ == "__main__":
    main()
