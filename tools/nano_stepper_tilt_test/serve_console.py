"""Local browser console for the Nano stepper and tilt test firmware."""

import argparse
import json
import threading
import time
import webbrowser
from collections import deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import serial
from serial.tools import list_ports

HOST = "127.0.0.1"
WEB = Path(__file__).with_name("web")
FILES = {
    "/": ("index.html", "text/html"),
    "/console.css": ("console.css", "text/css"),
    "/console.js": ("console.js", "text/javascript"),
    "/model.js": ("model.js", "text/javascript"),
}


class ConsoleError(Exception):
    pass


class Gimbal:
    def __init__(self):
        self.lock = threading.Lock()
        self.port = None
        self.link = "offline"
        self.base = None
        self.tilt = None
        self.stop_deadline = 0
        self.browser_lease = 0
        self.next_heartbeat = 0
        self.yaw_steps = None
        self.tilt_pulse = None
        self.events = deque(maxlen=12)
        self.seq = 0
        self.revision = 0

    def log(self, message, kind="info"):
        self.seq += 1
        self.events.appendleft({
            "id": self.seq, "time": time.strftime("%H:%M:%S"),
            "message": message, "kind": kind,
        })

    def state(self):
        with self.lock:
            self.revision += 1
            return {
                "revision": self.revision,
                "link": self.link, "port": self.port.port if self.port else None,
                "base": self.base.copy() if self.base else None,
                "tilt": self.tilt.copy() if self.tilt else None,
                "stopping": bool(self.stop_deadline),
                "yawSteps": self.yaw_steps, "tiltPulse": self.tilt_pulse,
                "events": list(self.events),
            }

    def connect(self, name):
        with self.lock:
            if self.port:
                raise ConsoleError("请先断开当前串口。")
            candidates = {device.device for device in list_ports.comports() if device.vid is not None}
            if not isinstance(name, str) or name not in candidates:
                raise ConsoleError("未找到这个 USB 串口，请刷新端口列表。")
            port = serial.Serial(name, 9600, timeout=0.08, write_timeout=0.3)
            self.port = port
            self.link = "connecting"
            self.yaw_steps = self.tilt_pulse = None
            self.log(f"正在连接 {name}")
            threading.Thread(target=self.read_port, args=(port,), daemon=True).start()

    def close_port(self):
        if self.port:
            try:
                self.port.close()
            except (OSError, serial.SerialException):
                pass
        self.port = self.base = self.tilt = None
        self.stop_deadline = 0
        self.link = "offline"
        self.yaw_steps = self.tilt_pulse = None

    def disconnect(self):
        with self.lock:
            if self.port:
                try:
                    self.port.write(b"X\n")
                except (OSError, serial.SerialException):
                    pass
                self.close_port()
                self.log("串口已断开")

    def write(self, command):
        try:
            self.port.write((command + "\n").encode("ascii"))
        except (OSError, serial.SerialException) as exc:
            self.close_port()
            self.log("串口写入失败", "warn")
            raise ConsoleError("串口写入失败，请重新连接。") from exc

    def read_port(self, port):
        started = time.monotonic()
        probe_at = started + 2
        buffer = bytearray()
        try:
            while True:
                buffer.extend(port.read(64))
                with self.lock:
                    if self.port is not port:
                        return
                    while b"\n" in buffer:
                        line, _, buffer = buffer.partition(b"\n")
                        self.handle_line(line.decode("ascii", errors="replace").strip())
                        if self.port is not port:
                            return
                    now = time.monotonic()
                    if self.link == "connecting" and now >= probe_at:
                        if now - started >= 6:
                            self.close_port()
                            self.log("Nano 握手超时，请检查端口和测试固件", "warn")
                            return
                        self.write("?")
                        probe_at = now + .7
                    if self.link == "ready":
                        self.tick(now)
        except (OSError, serial.SerialException, ConsoleError, AttributeError):
            with self.lock:
                if self.port is port:
                    self.close_port()
                    self.log("串口已断开，请重新连接", "warn")

    def tick(self, now):
        if self.base and self.base["mode"] == "continuous" and not self.base["stopping"] and not self.stop_deadline:
            if now >= self.browser_lease:
                self.stop_base(now)
                self.log("控制页面失联，已请求停止连续旋转", "warn")
                return
            if now >= self.next_heartbeat:
                self.write("K")
                self.next_heartbeat = now + .35
        deadlines = (self.base and self.base["deadline"], self.tilt and self.tilt["deadline"], self.stop_deadline)
        if any(deadline and now >= deadline for deadline in deadlines):
            self.write("X")
            self.close_port()
            self.log("指令响应超时，已请求停止并断开串口", "warn")

    def handle_line(self, line):
        if line == "STEPPER_TILT 3":
            if self.link == "connecting":
                self.link = "ready"
                self.yaw_steps = 0
                self.log(f"{self.port.port} 已连接，当前位置作为旋转零点", "ok")
            return
        if self.link == "connecting" and (line.startswith("STEPPER_TILT ") or line.startswith("GIMBAL ")):
            self.close_port()
            self.log("检测到旧固件，请烧录新版步进和俯仰固件", "warn")
            return
        if line in ("ERROR STEP", "ERROR TILT"):
            if line == "ERROR STEP":
                self.base = None
            else:
                self.tilt = None
            self.log(f"Nano 拒绝指令（{line}）", "warn")
            return
        if line == "STOPPED":
            self.stop_deadline = 0
            self.log("两轴输出已停止")
            return
        if line == "BASE_IDLE":
            if self.base:
                self.base = self.yaw_steps = None
            self.log("底座已停止")
            return
        if line == "TILT_STOP":
            self.tilt = self.tilt_pulse = None
            self.log("俯仰输出已停止")
            return
        if line == "TILT_IDLE":
            return
        label, _, count = line.rpartition(" ")
        try:
            value = int(count)
        except ValueError:
            return
        if label == "STEP_AT" and self.base:
            self.base["progress"] = value
        elif label in ("DONE STEP", "BASE_STOP", "BASE_TIMEOUT") and self.base:
            if self.yaw_steps is not None:
                self.yaw_steps += value
            self.base = None
            if label == "BASE_TIMEOUT":
                self.log(f"连续旋转超时停止 · 已输出 {value:+d} 半步", "warn")
            else:
                self.log(f"底座{'完成' if label == 'DONE STEP' else '已停止'} · 已输出 {value:+d} 半步", "ok")
        elif label == "TILT_AT" and self.tilt:
            self.tilt["progress"] = value
        elif label == "DONE TILT" and self.tilt:
            self.tilt_pulse = value
            self.tilt = None
            self.log(f"俯仰指令完成 · {value} µs", "ok")

    def stop_base(self, now):
        if self.base and not self.base["stopping"]:
            self.write("B")
            self.base["stopping"] = True
            self.base["deadline"] = now + 2

    def action(self, name, payload):
        if name == "connect":
            self.connect(payload.get("port"))
            return
        if name == "disconnect":
            self.disconnect()
            return
        with self.lock:
            if self.link != "ready":
                raise ConsoleError("请先连接 Nano。")
            now = time.monotonic()
            if name == "keep":
                if self.base and self.base["mode"] == "continuous":
                    self.browser_lease = now + 2.5
                return
            if name == "stop":
                if not self.stop_deadline:
                    self.write("X")
                    self.stop_deadline = now + 2
                return
            if self.stop_deadline:
                raise ConsoleError("正在停止，请稍等。")
            if name == "base-stop":
                self.stop_base(now)
                return
            if name == "tilt-stop":
                if self.tilt and not self.tilt["stopping"]:
                    self.write("H")
                    self.tilt["stopping"] = True
                    self.tilt["deadline"] = now + 2
                return
            if name in ("step", "continuous", "zero") and self.base:
                raise ConsoleError("底座正在转动，请先停止。")
            if name == "zero":
                self.yaw_steps = 0
                self.log("已将当前位置记为旋转零点")
                return
            value = payload.get("value")
            if type(value) is not int:
                raise ConsoleError("请输入整数。")
            interval = payload.get("intervalMs", 6)
            if name in ("step", "continuous") and (type(interval) is not int or not 4 <= interval <= 16):
                raise ConsoleError("步进间隔须为 4～16 ms。")
            if name == "step" and 0 < abs(value) <= 4096:
                self.write(f"S{value:+d}:{interval}")
                self.base = {"mode": "step", "progress": 0, "value": value, "intervalMs": interval,
                             "deadline": now + abs(value) * interval / 1000 + 4, "stopping": False}
                self.log(f"底座开始 {value:+d} 半步 · {interval} ms/半步")
            elif name == "continuous" and value in (-1, 1):
                self.write(f"C{'+' if value > 0 else '-'}:{interval}")
                self.base = {"mode": "continuous", "progress": 0, "value": value, "intervalMs": interval,
                             "deadline": 0, "stopping": False}
                self.browser_lease = now + 2.5
                self.next_heartbeat = now + .35
                self.log(f"底座开始连续{'正转' if value > 0 else '反转'} · {interval} ms/半步")
            elif name == "tilt" and 500 <= value <= 2300:
                if self.tilt:
                    raise ConsoleError("俯仰正在动作，请稍等。")
                slow = payload.get("slow", False)
                if type(slow) is not bool:
                    raise ConsoleError("缓启动选项无效。")
                if slow and self.tilt_pulse is None:
                    raise ConsoleError("缓启动需要已知起点，请先发送一次普通俯仰。")
                self.write(f"{'R' if slow else 'P'}{value}")
                self.tilt = {"value": value, "progress": self.tilt_pulse if slow else value, "slow": slow, "deadline": now + 7, "stopping": False}
                self.log(f"俯仰{'缓启动' if slow else '动作'} · 目标 {value} µs")
            else:
                raise ConsoleError("指令超出可用范围。")


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *_):
        pass

    def reply(self, body, content_type="application/json", status=200):
        self.send_response(status)
        self.send_header("Content-Type", f"{content_type}; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.end_headers()
        try:
            self.wfile.write(body)
        except (BrokenPipeError, ConnectionResetError):
            pass

    def json(self, obj, status=200):
        self.reply(json.dumps(obj, ensure_ascii=False).encode("utf-8"), status=status)

    def path_is_local(self):
        return self.headers.get("Host") == self.server.authority

    def do_GET(self):
        if not self.path_is_local():
            self.json({"error": "请从本机地址打开控制台。"}, 403)
        elif self.path in FILES:
            file, content_type = FILES[self.path]
            self.reply((WEB / file).read_bytes(), content_type)
        elif self.path == "/api/state":
            self.json(self.server.gimbal.state())
        elif self.path == "/api/ports":
            devices = list_ports.comports()
            self.json({"ports": [
                {"name": device.device, "label": device.description}
                for device in sorted(devices) if device.vid is not None
            ]})
        else:
            self.json({"error": "地址不存在。"}, 404)

    def do_POST(self):
        if not self.path_is_local() or self.headers.get("Origin") != self.server.url:
            self.json({"error": "仅允许从本机控制台发送指令。"}, 403)
            return
        action = self.path.removeprefix("/api/")
        if not self.path.startswith("/api/") or action not in {
            "connect", "disconnect", "step", "tilt", "zero", "stop", "continuous", "base-stop", "tilt-stop", "keep",
        }:
            self.json({"error": "指令不存在。"}, 404)
            return
        try:
            size = int(self.headers.get("Content-Length", "0"))
            if not 0 < size <= 1024 or self.headers.get_content_type() != "application/json":
                raise ValueError
            payload = json.loads(self.rfile.read(size))
            if not isinstance(payload, dict):
                raise ValueError
        except (ValueError, UnicodeDecodeError):
            self.json({"error": "请求格式无效。"}, 400)
            return
        try:
            self.server.gimbal.action(action, payload)
        except (OSError, serial.SerialException, ConsoleError) as exc:
            self.json({"error": str(exc)}, 409)
            return
        self.json(self.server.gimbal.state())


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--port", type=int, default=8765)
    parser.add_argument("--no-browser", action="store_true")
    args = parser.parse_args()
    with ThreadingHTTPServer((HOST, args.port), Handler) as server:
        server.authority = f"{HOST}:{server.server_port}"
        server.url = f"http://{server.authority}"
        server.gimbal = Gimbal()
        print(f"云台控制台 {server.url}", flush=True)
        if not args.no_browser:
            webbrowser.open(server.url)
        try:
            server.serve_forever()
        except KeyboardInterrupt:
            pass
        finally:
            server.gimbal.disconnect()


if __name__ == "__main__":
    main()
