"""Run a harmless stand-in executable under the exact argv in an isolated Linux directory."""

import http.client
import json
import os
import shutil
import signal
import socket
import subprocess
import sys
import tempfile
import time
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from offsets import AXES, Problem
from panel import Panel
from target import COMMAND, Target

# Copy the interpreter to a private temporary directory. sitecustomize simulates
# the graphical executable without touching a serial port, camera, or robot.
STAND_IN = """
import os, signal, time
from pathlib import Path
if 'yaw_offset: 2' in Path('configs/sentry.yaml').read_text():
    os._exit(25)
if 'yaw_offset: 3' in Path('configs/sentry.yaml').read_text():
    os._exit(0)
def stop(*_):
    if not Path('hang').exists():
        os._exit(0)
signal.signal(signal.SIGINT, stop)
with open('started', 'a') as f:
    f.write(str(os.getpid())+'\\n')
while True:
    time.sleep(0.05)
"""


@unittest.skipUnless(sys.platform == "linux", "requires Ubuntu /proc and pidfd")
class LinuxIntegration(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.TemporaryDirectory()
        self.root = Path(self.dir.name)
        self.addCleanup(self.dir.cleanup)
        self.addCleanup(self.cleanup_children)
        self.env = dict(
            os.environ, PYTHONPATH=str(self.root), DISPLAY=os.environ.get("DISPLAY") or ":0"
        )
        self.saved_display = os.environ.get("DISPLAY")
        os.environ["DISPLAY"] = self.env["DISPLAY"]
        (self.root / "configs").mkdir()
        self.file = self.root / COMMAND[1]
        self.initial = b"yaw_offset: -0.8 # yaw\npitch_offset: -1\n"
        self.file.write_bytes(self.initial)
        shutil.copy(sys.executable, self.root / COMMAND[0])
        (self.root / "sitecustomize.py").write_text(STAND_IN)
        self.data = self.root / "data"
        self.data.mkdir()
        self.target = Target(self.root, self.data, stop_timeout=0.4, observe=0.3)
        self.panel = Panel(
            self.root, self.data, dict.fromkeys(AXES, ("-10", "10")), (), self.target
        )
        self.children = []
        self.start()

    def start(self):
        p = subprocess.Popen(COMMAND, cwd=self.root, env=self.env, start_new_session=True)
        self.children.append(p)
        for _ in range(100):
            marker = self.root / "started"
            if marker.exists() and str(p.pid) in marker.read_text().splitlines():
                return
            time.sleep(0.025)
        self.fail("test process did not initialize")

    def cleanup_children(self):
        if self.saved_display is None:
            os.environ.pop("DISPLAY", None)
        else:
            os.environ["DISPLAY"] = self.saved_display
        if not hasattr(self, "children"):
            return
        for p in self.children + [self.target.child]:
            if p is not None and p.poll() is None:
                p.terminate()
                p.wait(timeout=3)

    def request(self, yaw="1"):
        state = self.panel.state()
        self.assertEqual(state["reason"], "")
        return {
            "id": "f" * 32,
            "yaw_offset": yaw,
            "pitch_offset": "-1",
            "revision": state["revision"],
            "instance": state["instance"],
        }

    def apply(self, yaw):
        req = self.request(yaw)
        self.panel.submit(req)
        self.panel.worker.join(timeout=5)
        self.assertFalse(self.panel.worker.is_alive())
        job = self.panel.latest()
        self.assertEqual(self.panel.submit(req)["status"], job["status"])
        return job

    def test_switch_and_detach(self):
        job = self.apply("1")
        self.assertEqual(job["status"], "ok", job)
        self.assertEqual(self.children[0].wait(timeout=1), 0)
        child = self.target.child
        self.assertEqual(os.getsid(child.pid), child.pid)
        self.assertEqual(self.file.read_bytes(), self.initial.replace(b"-0.8", b"1"))
        self.panel.shutdown()
        self.assertTrue(Target(self.root, self.data).scan().startswith(str(child.pid) + "-"))
        self.assertEqual(len((self.root / "started").read_text().splitlines()), 2)

    @unittest.skipIf(hasattr(os, "geteuid") and os.geteuid() == 0, "CLI requires a normal user")
    def test_cli_survives_panel_shutdown(self):
        """Exercise a separate server, including stopping it while a save is running."""
        tool = self.root / "sentry_web"
        tool.mkdir()
        for src in Path(__file__).resolve().parents[1].glob("*.py"):
            shutil.copy(src, tool)
        with socket.socket() as sock:
            sock.bind(("127.0.0.1", 0))
            port = sock.getsockname()[1]
        server = subprocess.Popen(
            [
                sys.executable,
                "-B",
                str(tool / "server.py"),
                "--profile",
                "deployed",
                "--host",
                "127.0.0.1",
                "--port",
                str(port),
            ],
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
            encoding="utf-8",
        )
        con = http.client.HTTPConnection("127.0.0.1", port, timeout=3)
        headers = {"Origin": f"http://127.0.0.1:{port}", "Content-Type": "application/json"}

        def call(path, data=None):
            con.request(
                "POST" if data else "GET",
                "/api/" + path,
                json.dumps(data) if data else None,
                headers,
            )
            response = con.getresponse()
            result = json.loads(response.read())
            self.assertIn(response.status, (200, 202), result)
            self.assertIsNone(response.getheader("Set-Cookie"))
            return result

        try:
            address = next(line for line in server.stdout if "面板地址" in line)
            self.assertIn(headers["Origin"], address)
            state = call("state")
            call("save", self.request())
            server.send_signal(signal.SIGINT)
            self.assertEqual(server.wait(timeout=12), 0)
            self.assertEqual(self.children[0].wait(timeout=2), 0)
            self.assertEqual(self.file.read_bytes(), self.initial.replace(b"-0.8", b"1"))
            active = self.target.scan()
            self.assertTrue(active and active != state["instance"])
        finally:
            con.close()
            if server.poll() is None:
                server.terminate()
                server.wait(timeout=12)
            server.stdout.close()
            active = self.target.scan()
            if active:
                self.target.stop(active)

    def test_rollback(self):
        with self.assertLogs(level="ERROR"):
            job = self.apply("2")
        self.assertEqual(job["status"], "error")
        self.assertIn("已恢复", job["message"])
        self.assertEqual(self.file.read_bytes(), self.initial)
        self.assertIsNotNone(self.target.scan())

    def test_normal_exit_no_relaunch(self):
        self.assertEqual(self.apply("3")["status"], "stopped")
        self.assertIsNone(self.target.scan())

    def test_timeout_never_forces(self):
        (self.root / "hang").touch()
        with self.assertLogs(level="ERROR"):
            self.assertIn("超时", self.apply("1")["message"])
        self.assertIsNone(self.children[0].poll())
        self.assertEqual(self.file.read_bytes(), self.initial)

    def test_duplicate_and_stale_identity(self):
        req = self.request()
        with self.assertRaises(Problem):
            self.panel.submit({**req, "instance": "other"})
        self.start()
        with self.assertRaises(Problem):
            self.panel.submit(req)
        self.assertTrue(all(p.poll() is None for p in self.children))
        self.assertEqual(self.file.read_bytes(), self.initial)


if __name__ == "__main__":
    unittest.main()
