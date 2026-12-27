"""The only executable, argument and signal supported by the panel."""

import os
import select
import signal
import subprocess
import sys
from pathlib import Path

from offsets import Problem

COMMAND = ("./auto_aim_debug_mpc", "configs/sentry.yaml")


class Target:
    def __init__(self, root, data, stop_timeout=10, observe=5):
        self.root = root
        self.exe = root / COMMAND[0]
        self.data = data
        self.stop_timeout = stop_timeout
        self.observe = observe
        self.child = None

    def _identity(self, proc):
        # comm can contain spaces and parentheses. starttime is field 22.
        ticks = (proc / "stat").read_bytes().rsplit(b")", 1)[1].split()[19]
        st = self.exe.stat()
        return f"{proc.name}-{ticks.decode()}-{st.st_dev}-{st.st_ino}"

    def scan(self):
        if not sys.platform.startswith("linux"):
            raise Problem("当前系统仅支持查看和管理预设。重启需要 Ubuntu。")
        if not (hasattr(os, "pidfd_open") and hasattr(signal, "pidfd_send_signal")):
            raise Problem("当前 Python 或内核缺少 pidfd 支持。")
        if not self.exe.is_file() or not os.access(self.exe, os.X_OK):
            raise Problem("工作目录中找不到可执行的 ./auto_aim_debug_mpc。")
        if self.child:
            self.child.poll()  # reap a previous instance after a manual exit
        found = []
        cmd = [os.fsencode(arg) for arg in COMMAND]
        for proc in Path("/proc").iterdir():
            if not proc.name.isdecimal():
                continue
            try:
                if proc.stat().st_uid != os.getuid():
                    continue
                argv = (proc / "cmdline").read_bytes().rstrip(b"\0").split(b"\0")
                if not argv or os.path.basename(argv[0]) != cmd[0][2:]:
                    continue
                if not (proc / "cwd").samefile(self.root):
                    continue
                if not (proc / "exe").samefile(self.exe):
                    raise Problem("可执行文件已更换或身份不符，请先手动重启。", 409)
                if argv != cmd:
                    raise Problem("检测到不同启动参数，请使用原命令并核对配置。", 409)
                found.append(self._identity(proc))
            except (FileNotFoundError, ProcessLookupError):
                continue
            except PermissionError as exc:
                raise Problem("没有权限确认进程身份，请使用启动自瞄的用户。") from exc
        if len(found) > 1:
            raise Problem("检测到多个匹配实例，已禁止操作。", 409)
        return found[0] if found else None

    def ensure_idle(self):
        if self.scan() is not None:
            raise Problem("已有实例在运行，取消切换。", 409)

    def environment(self, identity):
        pid = identity.split("-", 1)[0]
        raw = Path(f"/proc/{pid}/environ").read_bytes()
        env = dict(item.split(b"=", 1) for item in raw.split(b"\0") if b"=" in item)
        if not any(
            env.get(k) and env[k] == os.environb.get(k) for k in (b"DISPLAY", b"WAYLAND_DISPLAY")
        ):
            raise Problem("请在启动自瞄的同一图形桌面运行面板。")
        return env

    def stop(self, expected):
        # Never open a PID supplied by a client. Pin the kernel process first.
        identity = self.scan()
        if not identity or identity != expected:
            raise Problem("目标进程已改变，未发出信号。", 409)
        pid = int(identity.split("-", 1)[0])
        fd = os.pidfd_open(pid)
        try:
            env = self.environment(identity)
            if self.scan() != identity:
                raise Problem("目标进程已改变，未发出信号。", 409)
            poll = select.poll()
            poll.register(fd, select.POLLIN)
            signal.pidfd_send_signal(fd, signal.SIGINT)
            if not poll.poll(int(self.stop_timeout * 1000)):
                raise Problem("等待旧进程退出超时。未强杀、未改配置，请检查调试窗口。")
        finally:
            os.close(fd)
        return env

    def launch(self, env, expected):
        """Return None for a live process, otherwise the actual exit code."""
        log_path = self.data / "program.log"
        if log_path.exists() and log_path.stat().st_size >= 2_000_000:
            log_path.replace(self.data / "program.log.1")
        with log_path.open("ab") as log:
            st = self.exe.stat()
            if not expected.endswith(f"-{st.st_dev}-{st.st_ino}"):
                raise Problem("可执行文件已更换，取消启动。")
            self.ensure_idle()
            self.child = subprocess.Popen(
                COMMAND,
                cwd=self.root,
                env=env,
                shell=False,
                start_new_session=True,
                stdin=subprocess.DEVNULL,
                stdout=log,
                stderr=subprocess.STDOUT,
            )
        try:
            return self.child.wait(timeout=self.observe)
        except subprocess.TimeoutExpired:
            current = self.scan()
            if not current or not current.startswith(f"{self.child.pid}-"):
                raise Problem("无法确认新实例身份，请检查调试窗口。")
            return None
