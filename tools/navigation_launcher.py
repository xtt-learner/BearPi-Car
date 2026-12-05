"""Windows desktop entry: start a passive live gateway, then open its app window."""
import argparse
import ctypes
import json
import os
from pathlib import Path
import socket
import subprocess
import sys
import time
from urllib.error import HTTPError, URLError
from urllib.request import build_opener, ProxyHandler
from urllib.parse import urlsplit
import webbrowser

ROOT = Path(__file__).resolve().parents[1]
OPENER = build_opener(ProxyHandler({}))


def probe_backend(url):
    """False means not listening; a foreign HTTP service is an explicit error."""
    address = urlsplit(url)
    try:
        with socket.create_connection((address.hostname, address.port), timeout=.5):
            pass
    except (ConnectionRefusedError, TimeoutError):
        return False
    try:
        with OPENER.open(url + "/status", timeout=2) as response:
            status = json.loads(response.read(128 * 1024))
        if (not isinstance(status, dict) or status.get("mode") not in ("preview", "live")
                or not isinstance(status.get("manual_commands"), list) or "state" not in status):
            raise ValueError("unrecognized status")
        with OPENER.open(url + "/", timeout=2) as response:
            page = response.read(64 * 1024)
        if b"BearPi" not in page or b"gs-viewer" not in page:
            raise ValueError("unrecognized page")
        return True
    except HTTPError as exc:
        raise RuntimeError("导航台端口被其他 HTTP 服务占用，请先检查端口。") from exc
    except URLError as exc:
        if isinstance(exc.reason, ConnectionRefusedError) or getattr(exc.reason, "winerror", None) == 10061:
            return False
        raise RuntimeError("无法连接本机导航台：" + str(exc.reason)) from exc
    except (ValueError, TypeError) as exc:
        raise RuntimeError("导航台端口上运行的程序不是 BearPi 导航台。") from exc


def backend_command(root, python, port):
    command = [str(python), "-u", str(root / "tools/voice_gateway.py"), "--port", str(port),
               "--live", "--watch-car", "--scene", str(root / "dashboard/demo/scene_push_blue_cup.json")]
    brush = root.parents[1] / "tmp/bearpi-gs-tools/brush-v0.3.0/brush_app.exe"
    if brush.is_file():
        command.extend(["--brush", str(brush)])
    return command


def ensure_backend(command, url, runtime, timeout=30):
    if probe_backend(url):
        return None
    runtime.mkdir(parents=True, exist_ok=True)
    port = url.rsplit(":", 1)[-1]
    log_path = runtime / ("backend-" + port + ".log")
    with log_path.open("ab") as log:
        process = subprocess.Popen(command, cwd=ROOT, stdin=subprocess.DEVNULL,
                                   stdout=log, stderr=subprocess.STDOUT,
                                   creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
    (runtime / ("backend-" + port + ".pid")).write_text(str(process.pid), encoding="ascii")
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if process.poll() is not None:
            detail = log_path.read_text(encoding="utf-8", errors="replace")[-1800:]
            raise RuntimeError("后端启动失败。日志：" + str(log_path) + "\n\n" + detail)
        if probe_backend(url):
            return process
        time.sleep(.25)
    raise RuntimeError("后端仍未就绪，请查看日志：" + str(log_path))


def open_app_window(url):
    for directory, browser_path in (("ProgramFiles(x86)", "Microsoft/Edge/Application/msedge.exe"),
                                    ("ProgramFiles", "Microsoft/Edge/Application/msedge.exe"),
                                    ("ProgramFiles", "Google/Chrome/Application/chrome.exe")):
        browser = Path(os.environ.get(directory, "")) / browser_path
        if browser.is_file():
            subprocess.Popen([str(browser), "--app=" + url, "--window-size=1280,900"],
                             stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
            return
    webbrowser.open(url, new=1)


def launcher_mutex(port):
    if os.name != "nt":
        return None, None
    from ctypes import wintypes
    kernel = ctypes.WinDLL("kernel32", use_last_error=True)
    kernel.CreateMutexW.argtypes = (ctypes.c_void_p, wintypes.BOOL, wintypes.LPCWSTR)
    kernel.CreateMutexW.restype = wintypes.HANDLE
    kernel.CloseHandle.argtypes = (wintypes.HANDLE,)
    handle = kernel.CreateMutexW(None, False, "Local\\BearPiNavigationLauncher" + str(port))
    if not handle:
        raise ctypes.WinError(ctypes.get_last_error())
    if ctypes.get_last_error() == 183:
        kernel.CloseHandle(handle)
        return kernel, None
    return kernel, handle


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", type=int, default=8876)
    parser.add_argument("--check", action="store_true", help="Report readiness only; do not start anything")
    parser.add_argument("--no-window", action="store_true", help="Start/reuse backend without opening a browser")
    args = parser.parse_args()
    runtime = ROOT / "local_runtime"
    kernel, handle = None, None
    try:
        if not 1 <= args.port <= 65535:
            raise ValueError("端口必须是 1–65535")
        url = "http://127.0.0.1:" + str(args.port)
        if args.check:
            payload = {"url": url, "ready": probe_backend(url)}
        else:
            kernel, handle = launcher_mutex(args.port)
            if kernel is not None and handle is None:
                return 0
            python = Path(sys.executable).with_name("python.exe") if os.name == "nt" else Path(sys.executable)
            if not python.is_file():
                raise RuntimeError("找不到导航台 Python 环境：" + str(python))
            process = ensure_backend(backend_command(ROOT, python, args.port), url, runtime)
            payload = {"url": url, "ready": True, "started": process is not None,
                       "pid": process.pid if process is not None else None}
            if not args.no_window:
                open_app_window(url)
        if sys.stdout is not None:
            print(json.dumps(payload, ensure_ascii=False))
        return 0
    except Exception as exc:
        runtime.mkdir(parents=True, exist_ok=True)
        message = str(exc)
        with (runtime / "launcher.log").open("a", encoding="utf-8") as log:
            log.write(time.strftime("%Y-%m-%d %H:%M:%S ") + message + "\n")
        if args.check or args.no_window:
            if sys.stderr is not None:
                print(message, file=sys.stderr)
        elif os.name == "nt":
            ctypes.windll.user32.MessageBoxW(None, message, "BearPi 导航台启动失败", 0x10)
        return 1
    finally:
        if kernel is not None and handle is not None:
            kernel.CloseHandle(handle)


if __name__ == "__main__":
    raise SystemExit(main())
