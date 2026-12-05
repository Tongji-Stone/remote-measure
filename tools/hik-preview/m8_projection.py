"""USB projector for the M8 firmware verified on the workbench."""
import socket
import subprocess
import time

import numpy as np

M8_INPUT = "/sys/devices/20072000.i2c/i2c-0/0-0020/panel_hdmi_in"
ACTIVITY = "org.structuredlight.projector/.PatternActivity"
PORT = 18765
SIZE = (1280, 720)
SETTLE_SECONDS = .130
PERIOD_SECONDS = .200
MAX_OVERLAPPED_EXPOSURE_US = 56000


def adb(*args):
    try:
        return subprocess.check_output(
            ["adb", *args], stderr=subprocess.STDOUT, text=True, timeout=10,
            creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0),
        ).strip()
    except (OSError, subprocess.SubprocessError) as error:
        reason = getattr(error, "output", None) or str(error)
        raise RuntimeError(f"M8 USB 投影连接失败：{reason.strip()}") from error


def switch_input(value):
    result = adb("-d", "shell", f"printf %s {value} > {M8_INPUT} && cat {M8_INPUT}")
    if result != value:
        raise RuntimeError(f"M8 投影输入切换失败：返回 {result!r}，预期 {value}")


class UsbProjector:
    def __init__(self):
        self.connection = self.replies = None
        self.previous = None
        self.patterns = {}

    def open(self):
        if adb("-d", "shell", "getprop", "ro.product.device") != "rk3128_box":
            raise RuntimeError("USB 投影当前仅支持已验证的澳典 M8 固件")
        previous = adb("-d", "shell", "cat", M8_INPUT)
        if previous not in ("0", "1"):
            raise RuntimeError(f"M8 无法读取当前投影输入：{previous!r}")
        self.previous = previous
        if previous == "1":
            switch_input("0")
        adb("-d", "shell", "am", "start", "-W", "-n", ACTIVITY)
        serial = adb("-d", "get-serialno")
        forwards = [line.split() for line in adb("forward", "--list").splitlines()]
        if [serial, f"tcp:{PORT}", "tcp:8765"] not in forwards:
            adb("-d", "forward", "--no-rebind", f"tcp:{PORT}", "tcp:8765")
        self.connection = socket.create_connection(("127.0.0.1", PORT), timeout=2)
        self.connection.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.replies = self.connection.makefile("rb")
        if self.command("PING") != "READY 47":
            raise RuntimeError("M8 投影应用版本不匹配，请安装操作台配套 APK")

    def register(self, patterns, indices):
        self.patterns = {id(pattern): (pattern, index) for pattern, index in zip(patterns, indices, strict=True)}

    def command(self, command):
        self.connection.sendall((command + "\n").encode("ascii"))
        return self.replies.readline().decode("ascii").strip()

    def show(self, pattern):
        known = self.patterns.get(id(pattern))
        if known is None:
            level = int(pattern[0, 0])
            index = {0: 0, 64: 44, 96: 45, 255: 1}.get(level)
            if index is None or not np.all(pattern == level):
                raise ValueError("M8 USB 投影未预载该图案")
        else:
            index = known[1]
        sent = time.perf_counter()
        reply = self.command(f"SHOW {index}")
        if reply != f"OK {index}":
            raise RuntimeError(f"M8 未接受图案 {index}：{reply or '连接已断开'}")
        return sent

    def close(self):
        if self.replies is not None:
            self.replies.close()
        if self.connection is not None:
            self.connection.close()
        if self.previous == "1":
            switch_input("1")
