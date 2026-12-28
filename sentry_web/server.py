"""LAN panel. No command, file path or execution options come from HTTP."""

import argparse
import ipaddress
import json
import logging
import os
import signal
import socket
import sys
import threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

from offsets import AXES, REQUIRED, Problem, decimal
from panel import Panel

HERE = Path(__file__).resolve().parent
logger = logging.getLogger(__name__)
STATIC = {
    "/": ("index.html", "text/html"),
    "/style.css": ("style.css", "text/css"),
    "/app.js": ("app.js", "text/javascript"),
    "/icon.svg": ("icon.svg", "image/svg+xml"),
}


class Server(ThreadingHTTPServer):
    request_queue_size = 32
    daemon_threads = True

    def __init__(self, address, panel):
        super().__init__(address, Handler)
        self.panel = panel
        host, port = self.server_address
        self.host = host if port == 80 else f"{host}:{port}"


class Handler(BaseHTTPRequestHandler):
    server_version = "SentryPanel"
    sys_version = ""
    timeout = 8

    def log_message(self, *args):
        pass  # do not log user input or query strings

    def reply(self, body, status=200, mime="application/json"):
        if not isinstance(body, bytes):
            body = json.dumps(body, ensure_ascii=False).encode()
        self.send_response(status)
        self.send_header("Content-Type", mime + "; charset=utf-8")
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Referrer-Policy", "no-referrer")
        self.send_header(
            "Content-Security-Policy",
            "default-src 'self'; frame-ancestors 'none'; "
            "base-uri 'none'; object-src 'none'; form-action 'none'",
        )
        self.end_headers()
        self.wfile.write(body)

    def handle_request(self):
        try:
            self.dispatch()
        except Problem as exc:
            self.reply({"error": str(exc)}, exc.status)
        except (ConnectionError, TimeoutError):
            pass
        except (UnicodeError, ValueError, RecursionError):
            self.reply({"error": "请求内容无效。"}, 400)
        except Exception:
            logger.exception("Request failed")
            self.reply({"error": "操作失败，请检查面板终端。"}, 500)

    do_GET = do_POST = handle_request

    def dispatch(self):
        server, path = self.server, self.path
        if self.headers.get("Host") != server.host:
            raise Problem("请从终端显示的地址访问。", 403)
        post = self.command == "POST"
        if not post and path in STATIC:
            name, mime = STATIC[path]
            return self.reply((HERE / "static" / name).read_bytes(), mime=mime)
        if post:
            if (
                self.headers.get("Origin") != "http://" + server.host
                or self.headers.get_content_type() != "application/json"
            ):
                raise Problem("请求来源或类型错误。", 403)
            length = int(self.headers.get("Content-Length", 0))
            if not 0 < length <= 4096 or "Transfer-Encoding" in self.headers:
                raise Problem("请求大小不正确。", 413)
            data = json.loads(self.rfile.read(length))

        panel = server.panel
        if not post and path == "/api/state":
            return self.reply(panel.state())
        if not post and path.startswith("/api/jobs/"):
            job = panel.latest(path.split("/")[-1])
            if job:
                return self.reply(job)
        if post:
            if path == "/api/save":
                return self.reply(panel.submit(data), 202)
            if path in ("/api/presets/create", "/api/presets/update", "/api/presets/delete"):
                return self.reply(panel.preset(path.split("/")[-1], data))
        raise Problem("路径无效。", 404)


def lan_addresses():
    if not sys.platform.startswith("linux"):
        return []
    import fcntl
    import struct

    addresses = []
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as sock:
        for _, name in socket.if_nameindex():
            if name.startswith(("lo", "docker", "veth", "br-", "virbr")):
                continue
            try:
                iface = struct.pack("256s", name.encode()[:15])
                addr = socket.inet_ntoa(fcntl.ioctl(sock.fileno(), 0x8915, iface)[20:24])
            except OSError:
                continue
            if private(addr):
                addresses.append(addr)
    return addresses


def private(addr):
    ip = ipaddress.IPv4Address(addr)
    return any(
        ip in ipaddress.IPv4Network(net)
        for net in ("10.0.0.0/8", "172.16.0.0/12", "192.168.0.0/16", "127.0.0.0/8")
    )


def main():
    parser = argparse.ArgumentParser(description="哨兵偏移量调试面板")
    parser.add_argument("--root", type=Path, default=HERE.parent, help="原启动命令的工作目录")
    parser.add_argument("--host", help="指定局域网 IPv4，默认自动检测单张网卡")
    parser.add_argument("--port", type=int, default=8080)
    parser.add_argument("--yaw-range", nargs=2, default=["-10", "10"])
    parser.add_argument("--pitch-range", nargs=2, default=["-10", "10"])
    parser.add_argument(
        "--profile",
        choices=("repo", "deployed"),
        default="repo",
        help="deployed 仅适用于已核对的其他版本，跳过仓库专属键检查",
    )
    args = parser.parse_args()
    if hasattr(os, "geteuid") and os.geteuid() == 0:
        parser.error("请使用启动自瞄的普通用户，无需 sudo。")
    root = args.root.resolve()
    if not root.is_dir():
        parser.error("工作目录不存在。")
    host = args.host
    if not host:
        found = lan_addresses()
        if len(found) > 1:
            parser.error("检测到多张网卡，请使用 --host 选择一个地址 " + ", ".join(found))
        host = found[0] if found else "127.0.0.1"
    try:
        if not private(host) or not 1 <= args.port <= 65535:
            raise ValueError
    except ValueError:
        parser.error("请使用私有网络或本机 IPv4 地址并指定有效端口。")
    limits = dict(zip(AXES, (args.yaw_range, args.pitch_range)))
    try:
        for low, high in limits.values():
            if decimal(low) >= decimal(high):
                parser.error("角度下限应小于上限。")
    except Problem as exc:
        parser.error(str(exc))
    data = HERE / "data"
    data.mkdir(mode=0o700, exist_ok=True)
    with (data / "panel.lock").open("a") as lock:
        if sys.platform.startswith("linux"):
            import fcntl

            try:
                fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                parser.error("已有面板运行，请关闭旧面板。")
        panel = Panel(root, data, limits, REQUIRED if args.profile == "repo" else ())
        with Server((host, args.port), panel) as http:

            def stop(*_):
                threading.Thread(target=http.shutdown, daemon=True).start()

            for sig in ("SIGTERM", "SIGINT", "SIGHUP"):
                if hasattr(signal, sig):
                    signal.signal(getattr(signal, sig), stop)
            print(
                f"工作目录  {root}\n配置检查  {args.profile}\n"
                f"面板地址  http://{http.host}\n"
                "能访问此地址的设备都可以调参和重启自瞄。仅限可信局域网。Ctrl+C 关闭面板。",
                flush=True,
            )
            try:
                http.serve_forever()
            finally:
                panel.shutdown()


if __name__ == "__main__":
    try:
        main()
    except OSError as exc:
        sys.exit(f"面板启动失败 {exc}")
