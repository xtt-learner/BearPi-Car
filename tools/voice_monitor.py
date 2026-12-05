#!/usr/bin/env python3
"""Live browser view of the BearPi voice handset log.

Reads the handset's USB serial log ([VOICE] ID=..., [REMOTE] ...), turns it
into a timeline of recognized command IDs with their report result, and
serves a single-page UI on http://127.0.0.1:8770/ by default.

The page also works without hardware: use the simulation buttons to inject
IDs, and it will show the same timeline the serial port would produce.
"""

import argparse
import json
import re
import sys
import threading
import time
import webbrowser
from collections import Counter, deque
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.request import ProxyHandler, Request, build_opener

ROOT = Path(__file__).resolve().parents[1]
PAGE = Path(__file__).with_name("voice_monitor.html")
for _extra in (ROOT / ".pydeps",):
    if _extra.is_dir() and str(_extra) not in sys.path:
        sys.path.insert(0, str(_extra))

try:
    import serial
    from serial.tools import list_ports
except Exception:  # demo mode: no pyserial installed
    serial = None
    list_ports = None

BASE_NAMES = {0: "待机/无结果", 1: "唤醒", 22: "前进", 23: "后退", 24: "停车"}
ID_LINE = re.compile(r"\[VOICE\] ID=(\d{1,3})")
LOCAL_LINE = re.compile(r"\[LOCAL\] ID=(\d{1,3})")
REPORT_OK = re.compile(r"\[REMOTE\] ID=(\d{1,3}) reported HTTP=(\d{3})")
REPORT_FAIL = re.compile(r"\[REMOTE\] ID=(\d{1,3}) report failed(?: HTTP=(\d{3}))?:?\s*(.*)")
I2C_ERROR = re.compile(r"\[VOICE\] I2C (?:read|init) error=(0x[0-9A-Fa-f]+)")
MAX_EVENTS = 100
MAX_LOGS = 240


def map_names(path):
    """Read the gateway's voice_map.json so IDs show their intent."""
    try:
        from voice_map import VoiceMap
        voice_map = VoiceMap(path)
    except Exception:
        return {}
    names = {}
    for command_id, spec in voice_map.commands.items():
        action = spec["do"]
        if action == "forward":
            names[command_id] = "前进"
        elif action == "backward":
            names[command_id] = "后退"
        elif action == "stop":
            names[command_id] = "停车"
        elif action == "turn":
            names[command_id] = ("左转" if spec["deg"] > 0 else "右转") + "%.0f°" % abs(spec["deg"])
        elif action == "target":
            labels = {"blue_cup": "蓝杯", "figurine": "摆件"}
            names[command_id] = "去" + labels.get(spec["target"], spec["target"])
        elif action == "home":
            names[command_id] = "回起点"
        elif action == "fast":
            names[command_id] = "急速模式"
        elif action == "level":
            names[command_id] = "调速"
        elif action == "macro":
            names[command_id] = "组合动作"
    return names


def parse_names(spec):
    names = dict(BASE_NAMES)
    for item in (spec or "").split(","):
        if "=" not in item:
            continue
        key, value = item.split("=", 1)
        try:
            names[int(key)] = value.strip() or ("ID " + key.strip())
        except ValueError:
            continue
    return names


def port_rows():
    """USB serial ports first; Bluetooth virtual ports are listed but not auto-picked."""
    if list_ports is None:
        return []
    rows = []
    for info in list_ports.comports():
        hwid = (info.hwid or "").upper()
        bluetooth = "BTHENUM" in hwid
        description = info.description or ""
        if any(ord(ch) > 127 for ch in description):
            description = "蓝牙串口" if bluetooth else "串口设备"
        rows.append({
            "device": info.device,
            "description": description,
            "bluetooth": bluetooth,
            "usb": ("USB" in hwid) and not bluetooth,
        })
    rows.sort(key=lambda row: row["device"])
    return rows


class Monitor:
    def __init__(self, names, baud, gateway_url):
        self.lock = threading.Lock()
        self.names = names
        self.baud = baud
        self.events = deque(maxlen=MAX_EVENTS)
        self.logs = deque(maxlen=MAX_LOGS)
        self.counts = Counter()
        self.gaps = deque(maxlen=30)
        self.seq = 0
        self.started = time.time()
        self.last_id_at = None
        self.last_wake = None
        self.last_nonzero = None
        self.serial = {"status": "idle", "port": None, "detail": "未连接", "baud": baud}
        self.wifi = {"state": "unknown", "detail": ""}
        self.car = {"state": "unknown", "detail": ""}
        self.current_port = None
        self.shutdown = False
        self.gateway_url = (gateway_url or "").strip()
        self.gateway = {"reachable": False, "mode": None, "state": None, "error": None,
                        "last_command_id": None}
        self._ports = []
        self._ports_at = 0.0

    # -- state ---------------------------------------------------------
    def set_serial(self, status, port=None, detail=""):
        with self.lock:
            self.serial = {"status": status, "port": port, "detail": detail, "baud": self.baud}

    def connect(self, port):
        port = (port or "").strip() or None
        with self.lock:
            self.current_port = port
            self.serial = {
                "status": "connecting" if port else "idle",
                "port": port,
                "detail": "正在打开串口" if port else "未连接",
                "baud": self.baud,
            }

    def clear(self):
        with self.lock:
            self.events.clear()
            self.logs.clear()
            self.counts.clear()
            self.gaps.clear()
            self.last_nonzero = None
            self.last_id_at = None
            self.last_wake = None

    def inject(self, command_id, note=""):
        with self.lock:
            self._recognize(command_id, "sim", time.time())
            if self.events:
                self.events[0]["detail"] = note or "模拟注入"

    # -- parsing -------------------------------------------------------
    def feed(self, line):
        line = line.strip("\x00\r\n\t ")
        if not line:
            return
        if len(line) > 300:
            line = line[:300]
        now = time.time()
        kind = ("car" if "[CAR]" in line else
                "voice" if "[VOICE]" in line else
                "remote" if "[REMOTE]" in line else "raw")
        with self.lock:
            self.logs.append({"t": now, "kind": kind, "text": line})
            self._parse(line, now)

    def _parse(self, line, now):
        error = I2C_ERROR.search(line)
        if error:
            self.serial["detail"] = "I2C 读取错误 " + error.group(1)
            return

        match = ID_LINE.search(line)
        if match:
            command_id = int(match.group(1))
            if "dropped:" in line:
                self._drop(command_id, line.split("dropped:", 1)[1].strip(), now)
            else:
                self._recognize(command_id, "serial", now)
            return

        match = LOCAL_LINE.search(line)
        if match and "stopped" not in line and "refused" not in line and "failed" not in line:
            self._mark_local(int(match.group(1)), now)
            return

        match = REPORT_OK.search(line)
        if match:
            self._report(int(match.group(1)), "delivered", "HTTP " + match.group(2), now)
            return

        match = REPORT_FAIL.search(line)
        if match:
            detail = match.group(3).strip() or ("HTTP " + (match.group(2) or "?"))
            self._report(int(match.group(1)), "failed", detail, now)
            return

        if "F1 wake sent" in line:
            self.last_wake = now
        elif "NETWORK NOT FIND" in line:
            self.wifi = {"state": "offline", "detail": "未找到 BearPi-Car 热点：车端未上电或口令不符"}
        elif "association timed out" in line:
            self.wifi = {"state": "offline", "detail": "关联超时：热点未开或口令不符"}
        elif "Joining " in line:
            self.wifi = {"state": "connecting", "detail": "正在加入 BearPi-Car"}
        elif "DHCP ready" in line:
            self.wifi = {"state": "online", "detail": line.replace("[REMOTE] ", "")}
        elif "Wi-Fi link lost" in line:
            self.wifi = {"state": "offline", "detail": "链路断开，正在重连"}
        elif "Scan: " in line:
            self.wifi = {"state": "scanning", "detail": line.split("Scan: ", 1)[1]}
        elif "AP READY" in line:
            self.car = {"state": "ready", "detail": "热点与网页已就绪"}
        elif "WATCHDOG STOP" in line:
            self.car = {"state": "stopped", "detail": "看门狗停车"}
        elif "DRIVE STATE" in line:
            self.car = {"state": "driving", "detail": line.replace("[CAR] ", "")}
        elif "[CAR] STOP" in line:
            self.car = {"state": "stopped", "detail": "已停车"}

    def _recognize(self, command_id, source, now):
        gap = None
        if command_id and command_id != 1 and self.last_nonzero is not None:
            gap = int((now - self.last_nonzero) * 1000)
        if command_id == 1:
            status = "wake"
        elif command_id == 0:
            status = "idle"
        else:
            status = "simulated" if source == "sim" else "recognized"
        self.seq += 1
        event = {
            "seq": self.seq, "t": now, "id": command_id,
            "name": self.names.get(command_id, "ID " + str(command_id)),
            "status": status,
            "detail": "", "gap_ms": gap, "report_ms": None, "source": source,
        }
        self.events.appendleft(event)
        self.last_id_at = now
        if command_id and command_id != 1:
            self.counts[command_id] += 1
            if gap is not None:
                self.gaps.append(gap)
            self.last_nonzero = now

    def _report(self, command_id, status, detail, now):
        for event in self.events:
            if (event["id"] == command_id and event["status"] in ("recognized", "simulated")
                    and now - event["t"] < 3.0):
                event["status"] = status
                event["detail"] = detail
                event["report_ms"] = int((now - event["t"]) * 1000)
                return
        self.seq += 1
        self.events.appendleft({
            "seq": self.seq, "t": now, "id": command_id,
            "name": self.names.get(command_id, "ID " + str(command_id)),
            "status": status, "detail": detail, "gap_ms": None, "report_ms": None,
            "source": "serial",
        })

    def _drop(self, command_id, reason, now):
        for event in self.events:
            if (event["id"] == command_id and event["status"] in ("recognized", "simulated")
                    and now - event["t"] < 3.0):
                event["status"] = "dropped"
                event["detail"] = reason
                return
        self.seq += 1
        self.events.appendleft({
            "seq": self.seq, "t": now, "id": command_id,
            "name": self.names.get(command_id, "ID " + str(command_id)),
            "status": "dropped", "detail": reason, "gap_ms": None, "report_ms": None,
            "source": "serial",
        })

    def _mark_local(self, command_id, now):
        for event in self.events:
            if (event["id"] == command_id and event["status"] in ("recognized", "simulated")
                    and now - event["t"] < 3.0):
                event["status"] = "local"
                event["detail"] = "手持端本地执行"
                return

    # -- snapshots -----------------------------------------------------
    def snapshot(self):
        now = time.time()
        with self.lock:
            if now - self._ports_at > 2:
                self._ports = port_rows()
                self._ports_at = now
            events = []
            for event in self.events:
                item = dict(event)
                item["ago_ms"] = int((now - event["t"]) * 1000)
                events.append(item)
            gaps = list(self.gaps)
            quick = [{"id": key, "name": self.names[key]}
                     for key in sorted(self.names) if key != 1]
            return {
                "now": now,
                "started": self.started,
                "serial": dict(self.serial),
                "wifi": dict(self.wifi),
                "car": dict(self.car),
                "gateway": dict(self.gateway),
                "ports": self._ports,
                "events": events,
                "logs": list(self.logs)[-160:],
                "counts": {str(k): v for k, v in self.counts.items()},
                "quick": quick,
                "stats": {
                    "total": sum(self.counts.values()),
                    "last_minute": sum(1 for e in self.events
                                       if e["id"] not in (0, 1) and now - e["t"] <= 60),
                    "avg_gap_ms": int(sum(gaps) / len(gaps)) if gaps else None,
                    "last_id_ago_ms": int((now - self.last_id_at) * 1000) if self.last_id_at else None,
                    "last_wake_ago_ms": int((now - self.last_wake) * 1000) if self.last_wake else None,
                },
            }

    # -- workers -------------------------------------------------------
    def serial_loop(self):
        partial = b""
        while not self.shutdown:
            port = self.current_port
            if not port or serial is None:
                time.sleep(0.2)
                continue
            try:
                with serial.Serial(port, self.baud, timeout=0.2) as link:
                    self.set_serial("connected", port, "已连接，等待日志")
                    partial = b""
                    while not self.shutdown and self.current_port == port:
                        chunk = link.read(256)
                        if chunk:
                            partial += chunk
                            while b"\n" in partial:
                                raw, partial = partial.split(b"\n", 1)
                                self.feed(raw.decode("utf-8", "replace"))
                        else:
                            time.sleep(0.02)
                    if self.current_port != port:
                        self.set_serial("idle", None, "已断开")
            except Exception as exc:
                self.set_serial("error", port, str(exc)[:140])
                time.sleep(1.0)

    def gateway_loop(self):
        if not self.gateway_url:
            return
        opener = build_opener(ProxyHandler({}))
        url = self.gateway_url.rstrip("/") + "/status"
        while not self.shutdown:
            try:
                with opener.open(Request(url), timeout=0.4) as response:
                    data = json.load(response)
                with self.lock:
                    self.gateway = {
                        "reachable": True,
                        "mode": data.get("mode"),
                        "state": data.get("state"),
                        "error": data.get("error"),
                        "last_command_id": data.get("last_command_id"),
                    }
            except Exception:
                with self.lock:
                    self.gateway = {"reachable": False, "mode": None, "state": None,
                                    "error": None, "last_command_id": None}
            time.sleep(1.0)


class Handler(BaseHTTPRequestHandler):
    monitor = None

    def log_message(self, *args):
        pass

    def _send(self, payload, status=200, content_type="application/json; charset=utf-8"):
        body = (payload if isinstance(payload, bytes)
                else json.dumps(payload, ensure_ascii=False).encode("utf-8"))
        self.send_response(status)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path in ("/", "/index.html"):
            try:
                self._send(PAGE.read_bytes(), content_type="text/html; charset=utf-8")
            except OSError:
                self._send({"error": "voice_monitor.html missing"}, 500)
        elif self.path.startswith("/api/state"):
            self._send(self.monitor.snapshot())
        else:
            self._send({"error": "not found"}, 404)

    def do_POST(self):
        try:
            length = int(self.headers.get("Content-Length") or 0)
            payload = json.loads(self.rfile.read(length) or b"{}")
        except Exception:
            self._send({"error": "bad request"}, 400)
            return
        try:
            if self.path == "/api/inject":
                self.monitor.inject(int(payload.get("id")), str(payload.get("note") or ""))
            elif self.path == "/api/connect":
                self.monitor.connect(str(payload.get("port") or ""))
            elif self.path == "/api/disconnect":
                self.monitor.connect("")
            elif self.path == "/api/clear":
                self.monitor.clear()
            else:
                self._send({"error": "not found"}, 404)
                return
        except Exception as exc:
            self._send({"error": str(exc)}, 400)
            return
        self._send({"ok": True})


class MonitorServer(ThreadingHTTPServer):
    allow_reuse_address = False
    daemon_threads = True


def pick_port():
    rows = [row for row in port_rows() if row["usb"]]
    return rows[0]["device"] if len(rows) == 1 else None


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--serial-port", help="例如 COM4；默认自动选择唯一的 USB 串口")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--http-port", type=int, default=8770)
    parser.add_argument("--listen", default="127.0.0.1")
    parser.add_argument("--left-id", type=int, help="左转自学习口令的 ID")
    parser.add_argument("--right-id", type=int, help="右转自学习口令的 ID")
    parser.add_argument("--names", default="", help='补充名称，例如 "7=去蓝杯,8=去摆件"')
    parser.add_argument("--map", type=Path, default=Path(__file__).with_name("voice_map.json"),
                        help="用映射表里的动作名显示 ID（默认 tools/voice_map.json）")
    parser.add_argument("--gateway", default="http://127.0.0.1:8766",
                        help="语音网关地址，用于显示执行状态；传空字符串关闭")
    parser.add_argument("--open", action="store_true", help="启动后自动打开浏览器")
    args = parser.parse_args()

    names = map_names(args.map) if args.map else {}
    names.update(parse_names(args.names))
    if args.left_id:
        names[args.left_id] = "左转"
    if args.right_id:
        names[args.right_id] = "右转"

    monitor = Monitor(names, args.baud, args.gateway)
    Handler.monitor = monitor

    threading.Thread(target=monitor.serial_loop, daemon=True).start()
    if monitor.gateway_url:
        threading.Thread(target=monitor.gateway_loop, daemon=True).start()

    port = args.serial_port or pick_port()
    if port:
        monitor.connect(port)

    host = "127.0.0.1" if args.listen in ("0.0.0.0", "") else args.listen
    url = "http://%s:%d/" % (host, args.http_port)
    try:
        server = MonitorServer((args.listen, args.http_port), Handler)
    except OSError:
        print("端口 %d 已被占用，直接打开已有页面：%s" % (args.http_port, url), flush=True)
        if args.open:
            webbrowser.open(url)
        return
    print("voice monitor: " + url, flush=True)
    if args.open:
        threading.Timer(0.6, lambda: webbrowser.open(url)).start()
    if serial is None:
        print("pyserial 未安装：python -m pip install --target .pydeps pyserial", flush=True)
    if not port:
        print("未发现 USB 串口：打开页面选择端口后点“连接”", flush=True)
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        monitor.shutdown = True
        server.server_close()


if __name__ == "__main__":
    main()
