"""Compare complete USB projection sequences with and without overlapping camera capture."""
import argparse
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime
import json
from pathlib import Path
from queue import Queue
import time

from measure import frame, hik_camera, np, projector, wait_until


PATTERNS = [*range(2, 44), 1, 0]


def capture_serial(camera, display, delay):
    images, timings = [], []
    started = time.perf_counter()
    for index in PATTERNS:
        sent = time.perf_counter()
        display(index)
        image, triggered, _ = frame(camera, sent + delay)
        images.append(image)
        timings.append({"index": index, "trigger_after_send_ms": (triggered - sent) * 1000})
    return images, timings, time.perf_counter() - started


def capture_overlapped(camera, display, delay, period):
    sent_queue = Queue()
    images, timings = [], []
    started = time.perf_counter()

    def submit_patterns():
        for position, index in enumerate(PATTERNS):
            wait_until(started + position * period)
            sent = time.perf_counter()
            display(index)
            sent_queue.put((index, sent))

    with ThreadPoolExecutor(max_workers=1) as executor:
        sender = executor.submit(submit_patterns)
        for expected in PATTERNS:
            try:
                index, sent = sent_queue.get(timeout=3)
            except Exception:
                if sender.done():
                    sender.result()
                raise
            if index != expected:
                raise RuntimeError(f"Expected pattern {expected}, sent {index}")
            image, triggered, _ = frame(camera, sent + delay)
            images.append(image)
            timings.append({
                "index": index, "send_since_start_ms": (sent - started) * 1000,
                "trigger_after_send_ms": (triggered - sent) * 1000,
            })
        sender.result()
    return images, timings, time.perf_counter() - started


def assess(reference, samples):
    white, black = reference[-2:]
    dynamic = white - black
    usable = (dynamic >= 12) & (white < 250)
    if int(usable.sum()) < 300:
        raise RuntimeError("No usable projected white-to-black contrast on the camera")
    rows = []
    for index, ref, image in zip(PATTERNS, reference, samples):
        error = np.abs(image[usable] - ref[usable]) / dynamic[usable]
        rows.append({
            "index": index,
            "median_normalized_error": float(np.median(error)),
            "fraction_within_20_percent": float(np.mean(error <= .20)),
        })
    pairs = []
    for position in range(0, 42, 2):
        old_delta = reference[position] - reference[position + 1]
        new_delta = samples[position] - samples[position + 1]
        stable = usable & (np.abs(old_delta) >= 12)
        count = int(stable.sum())
        pairs.append({
            "indices": PATTERNS[position:position + 2], "pixels": count,
            "bit_agreement": float(np.mean(old_delta[stable] * new_delta[stable] > 0)) if count else None,
        })
    passed = all(row["median_normalized_error"] <= .10 and row["fraction_within_20_percent"] >= .90
                 for row in rows)
    pairs_passed = all(pair["bit_agreement"] >= .98 for pair in pairs if pair["pixels"] >= 300)
    return {"usable_pixels": int(usable.sum()), "frames": rows, "gray_pairs": pairs,
            "passed": passed and pairs_passed}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=18765)
    parser.add_argument("--exposure-us", type=float, default=50000)
    parser.add_argument("--delay-ms", type=float, default=130)
    parser.add_argument("--period-ms", type=float, default=200)
    parser.add_argument("--runs", type=int, default=5)
    args = parser.parse_args()
    if min(args.exposure_us, args.delay_ms, args.period_ms, args.runs) <= 0:
        parser.error("Exposure, delay, period, and repeats must be positive")
    root = Path(__file__).resolve().parents[3] / "data" / "sync_tests" / "m8_android"
    root.mkdir(parents=True, exist_ok=True)
    output = root / f"usb_sequence_{datetime.now():%Y%m%d_%H%M%S}.json"
    with hik_camera(args.exposure_us) as (camera, gain), projector("usb", args) as display:
        display(0)
        time.sleep(.4)
        reference, _, reference_seconds = capture_serial(camera, display, .30)
        time.sleep(.4)
        serial, serial_timings, serial_seconds = capture_serial(camera, display, args.delay_ms / 1000)
        result = {"parameters": vars(args), "gain_db": gain, "reference_seconds": reference_seconds,
                  "serial": {"seconds": serial_seconds, "timings": serial_timings,
                             **assess(reference, serial)}, "overlapped": []}
        output.write_text(json.dumps(result, indent=2), encoding="utf-8")
        print(f"Reference {reference_seconds:.2f}s; serial {serial_seconds:.2f}s; pass {result['serial']['passed']}",
              flush=True)
        for number in range(1, args.runs + 1):
            time.sleep(.4)
            images, timings, seconds = capture_overlapped(
                camera, display, args.delay_ms / 1000, args.period_ms / 1000)
            run = {"seconds": seconds, "timings": timings, **assess(reference, images)}
            result["overlapped"].append(run)
            output.write_text(json.dumps(result, indent=2), encoding="utf-8")
            print(f"Overlapped {number}: {seconds:.2f}s; pass {run['passed']}", flush=True)
    print(output, flush=True)
    if not result["serial"]["passed"] or not all(run["passed"] for run in result["overlapped"]):
        raise SystemExit(1)


if __name__ == "__main__":
    main()
