"""Build the M8 test app with the installed Android SDK and project OpenCV."""
import os
from pathlib import Path
import subprocess
import tempfile
import zipfile

import cv2
import numpy as np


def run(*args):
    subprocess.run([str(arg) for arg in args], check=True)


def main():
    source = Path(__file__).resolve().parent
    output = source.parents[2] / "data" / "sync_tests" / "m8_android"
    output.mkdir(parents=True, exist_ok=True)
    sdk = Path(os.environ.get("ANDROID_HOME") or Path(os.environ["LOCALAPPDATA"]) / "Android" / "Sdk")
    tools = sdk / "build-tools" / "36.0.0"
    android = sdk / "platforms" / "android-36" / "android.jar"
    signing_key = output / "test-signing.p12"
    if not signing_key.exists():
        run("keytool", "-genkeypair", "-keystore", signing_key, "-storepass", "android",
            "-alias", "projector-test", "-keyalg", "RSA", "-validity", "3650",
            "-dname", "CN=Structured Light Test")

    with tempfile.TemporaryDirectory() as tmp:
        work = Path(tmp)
        assets = work / "assets"
        assets.mkdir()
        ok, patterns = cv2.structured_light_GrayCodePattern.create(1280, 720).generate()
        if not ok or len(patterns) != 42:
            raise RuntimeError("Unexpected OpenCV Gray-code sequence")
        strips = {}
        for index, pattern in enumerate(patterns, start=2):
            strip = pattern[:1, :] if index < 24 else pattern[:, :1]
            if not np.all(pattern == strip):
                raise RuntimeError(f"Pattern {index} is not constant along its expected axis")
            strips[index] = strip
        strips[46] = ((np.arange(1280)[None, :] // 8) % 2 * 255).astype(np.uint8)
        strips[47] = ((np.arange(720)[:, None] // 8) % 2 * 255).astype(np.uint8)
        for index, strip in strips.items():
            cv2.imencode(".png", strip)[1].tofile(str(assets / f"{index}.png"))
        run("javac", "--release", "8", "-classpath", android, "-d", work, source / "PatternActivity.java")
        classes = sorted((work / "org").rglob("*.class"))
        run(tools / "d8.bat", "--min-api", "25", "--lib", android, "--output", work, *classes)
        unsigned = work / "unsigned.apk"
        run(tools / "aapt.exe", "package", "-f", "-M", source / "AndroidManifest.xml",
            "-A", assets, "-I", android, "-F", unsigned)
        with zipfile.ZipFile(unsigned, "a") as apk:
            apk.write(work / "classes.dex", "classes.dex", compress_type=zipfile.ZIP_DEFLATED)
        aligned = work / "aligned.apk"
        run(tools / "zipalign.exe", "-f", "4", unsigned, aligned)
        apk = output / "structured-light-projector.apk"
        run(tools / "apksigner.bat", "sign", "--ks", signing_key, "--ks-pass", "pass:android",
            "--ks-key-alias", "projector-test", "--out", apk, aligned)
        run(tools / "apksigner.bat", "verify", "--min-sdk-version", "25", apk)
    print(apk)


if __name__ == "__main__":
    main()
