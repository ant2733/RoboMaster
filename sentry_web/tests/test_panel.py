import http.client
import json
import os
import sys
import tempfile
import threading
import time
import unittest
from contextlib import closing
from pathlib import Path
from unittest.mock import patch

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from offsets import AXES, Document, Problem, decimal, validate
from panel import Panel
from server import Server

LIMITS = dict.fromkeys(AXES, ("-10", "10"))
INITIAL = (
    "# 测试副本\r\nmin_confidence: 0.8\r\nleft_yaw_offset: 2\r\n"
    "yaw_offset: -0.8 # degree -2.5\r\npitch_offset: -1  # degree 2\r\n"
    "roi:\r\n  yaw_offset: 0\r\nmin_confidence: 0.8\r\n"
).encode()
PAIR = {"yaw_offset": "-0.7", "pitch_offset": "-1.00"}


class FakeProcess:
    def __init__(self):
        self.identity = "123-11-12-13"
        self.stops = self.launches = 0
        self.delay = 0
        self.failure = False

    def scan(self):
        return self.identity

    def environment(self, identity):
        return {}

    def stop(self, identity):
        if identity != self.identity:
            raise Problem("stale")
        self.stops += 1
        self.identity = None
        return {}

    def ensure_idle(self):
        if self.identity:
            raise Problem("busy")

    def launch(self, env, expected):
        self.ensure_idle()
        self.launches += 1
        time.sleep(self.delay)
        if self.failure:
            return 1
        self.identity = str(123 + self.launches) + "-11-12-13"
        return None


class ConfigTests(unittest.TestCase):
    def test_only_one_span(self):
        for raw in [INITIAL, b"\xef\xbb\xbf" + INITIAL, INITIAL.replace(b"\r\n", b"\n")]:
            doc = Document.parse(raw)
            new = doc.replace(PAIR)
            self.assertEqual(new.raw, raw.replace(b"-0.8", b"-0.7"))
            self.assertEqual(new.values["pitch_offset"], "-1")

    def test_reject_ambiguous(self):
        for raw in [
            INITIAL + b"yaw_offset: 2",
            INITIAL + b"---\nmore: 0",
            INITIAL.replace(b"-0.8", b"&foo 0"),
            INITIAL.replace(b"-0.8", b"'5'"),
            INITIAL.replace(b"-0.8", b"~"),
            INITIAL.replace(b"pitch_offset", b"other"),
            b"tmp: &y 8\n" + INITIAL.replace(b"-0.8", b"*y"),
        ]:
            with self.assertRaises(Problem):
                Document.parse(raw)

    def test_limits(self):
        for invalid in ["", ".", "-", "nan", "1e3", "inf", True, 0, "0 # note", "3\n"]:
            with self.assertRaises(Problem):
                decimal(invalid)
        with self.assertRaises(Problem):
            validate({**PAIR, "yaw_offset": "-10.01"}, LIMITS)
        self.assertEqual(validate(PAIR, LIMITS), PAIR)

    def test_auto_fire_parse_and_replace(self):
        raw = INITIAL + b"auto_fire: true # shooter\r\n"
        doc = Document.parse(raw)
        self.assertEqual(doc.values["auto_fire"], "true")
        # Toggle auto_fire only, keeping offsets identical
        only_fire = doc.replace({"yaw_offset": "-0.8", "pitch_offset": "-1", "auto_fire": "false"})
        self.assertEqual(only_fire.raw, INITIAL + b"auto_fire: false # shooter\r\n")
        # Change both yaw_offset and auto_fire in one replace
        both = doc.replace({**PAIR, "auto_fire": "false"})
        self.assertEqual(
            both.raw,
            INITIAL.replace(b"-0.8", b"-0.7") + b"auto_fire: false # shooter\r\n",
        )
        # Reject invalid/quoted/duplicate auto_fire
        for bad in [
            INITIAL + b"auto_fire: 'true'\n",
            INITIAL + b"auto_fire: yes\n",
            INITIAL + b"auto_fire: 1\n",
            raw + b"auto_fire: false\n",
        ]:
            with self.assertRaises(Problem):
                Document.parse(bad)
        # Missing auto_fire in YAML cannot be toggled
        with self.assertRaises(Problem):
            Document.parse(INITIAL).replace({**PAIR, "auto_fire": "false"})


class PanelTests(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = Path(folder.name)
        self.file = self.root / "configs/sentry.yaml"
        self.file.parent.mkdir()
        self.file.write_bytes(INITIAL)
        self.target = FakeProcess()
        self.panel = Panel(self.root, self.root / "data", LIMITS, (), self.target)
        self.addCleanup(self.panel.shutdown)
        self.req = dict(
            **PAIR,
            id="a" * 32,
            instance=self.target.scan(),
            revision=self.panel.state()["revision"],
        )

    def test_presets_persist_and_compare_version(self):
        self.panel.preset("create", dict(**PAIR, name=" 基准 "))
        with self.assertRaises(Problem):
            self.panel.preset("create", dict(**PAIR, name="基准"))
        reopened = Panel(self.root, self.root / "data", LIMITS, (), self.target)
        preset = reopened.state()["presets"][0]
        self.assertEqual(preset["name"], "基准")
        reopened.preset("update", {**preset, "yaw_offset": "1.3"})
        with self.assertRaises(Problem):
            self.panel.preset("delete", {"name": "基准", "version": preset["version"]})
        self.panel.preset(
            "delete", {"name": "基准", "version": self.panel.state()["presets"][0]["version"]}
        )
        self.assertFalse(self.panel.state()["presets"])
        self.assertEqual(self.file.read_bytes(), INITIAL)
        self.assertEqual(self.target.stops, 0)

    def test_conflict(self):
        self.file.write_bytes(INITIAL + b"# outsider")
        with self.assertRaises(Problem):
            self.panel.submit(self.req)
        self.assertEqual(self.target.stops, 0)

    def test_invalid_target_or_repo_profile(self):
        self.panel.required = ["com_port"]
        self.assertIn("com_port", self.panel.state()["reason"])
        with self.assertRaises(Problem):
            self.panel.submit(self.req)
        self.target.identity = None
        with self.assertRaises(Problem):
            self.panel.submit(self.req)
        self.assertEqual(self.target.stops, 0)

    def test_no_change(self):
        with self.assertRaises(Problem):
            self.panel.submit({**self.req, "yaw_offset": "-0.80"})
        self.assertEqual(self.target.stops, 0)

    def test_duplicate_jobs(self):
        self.target.delay = 0.1
        self.panel.submit(self.req)
        self.panel.submit(self.req)
        with self.assertRaises(Problem):
            self.panel.submit({**self.req, "id": "b" * 32})
        self.panel.shutdown()
        self.assertEqual(self.target.stops, 1)
        self.assertEqual(self.target.launches, 1)
        self.assertEqual(self.panel.latest()["status"], "ok")
        self.assertEqual(self.file.read_bytes(), INITIAL.replace(b"-0.8", b"-0.7"))

    def test_write_failure(self):
        with (
            patch.object(self.panel.config, "stage", side_effect=PermissionError),
            self.assertLogs(level="ERROR"),
        ):
            self.panel.submit(self.req)
            self.panel.shutdown()
        self.assertEqual(self.target.stops, 0)
        self.assertEqual(self.file.read_bytes(), INITIAL)

    def test_rollback_fail_only_once(self):
        self.target.failure = True
        with self.assertLogs(level="ERROR"):
            self.panel.submit(self.req)
            self.panel.shutdown()
        self.assertEqual(self.target.launches, 2)
        self.assertEqual(self.panel.latest()["status"], "error")
        self.assertEqual(self.file.read_bytes(), INITIAL)

    @unittest.skipUnless(os.name == "posix", "symlink fixture")
    def test_symlink(self):
        real = self.file.with_name("real.yaml")
        self.file.rename(real)
        self.file.symlink_to(real)
        panel = Panel(self.root, self.root / "data", LIMITS, (), self.target)
        panel.submit(self.req)
        panel.shutdown()
        self.assertTrue(self.file.is_symlink())
        self.assertEqual(real.read_bytes(), INITIAL.replace(b"-0.8", b"-0.7"))

    def test_http_boundary(self):
        with Server(("127.0.0.1", 0), self.panel) as server:
            threading.Thread(target=server.serve_forever, daemon=True).start()

            def request(path, data=None, **headers):
                with closing(http.client.HTTPConnection(server.host, timeout=3)) as con:
                    headers = {
                        "Origin": "http://" + server.host,
                        "Content-Type": "application/json",
                        **headers,
                    }
                    con.request(
                        "POST" if data else "GET",
                        "/api/" + path,
                        json.dumps(data) if data else None,
                        headers,
                    )
                    r = con.getresponse()
                    self.assertIsNone(r.headers.get("Set-Cookie"))
                    return r.status, json.loads(r.read())

            try:
                status, state = request("state")
                self.assertEqual(status, 200)
                self.assertNotIn("csrf", state)
                self.assertEqual(request("login", {"code": "12345678"})[0], 404)
                preset = {**PAIR, "name": "基准"}
                self.assertEqual(request("presets/create", preset)[0], 200)
                self.assertEqual(request("state")[1]["presets"][0]["name"], "基准")
                self.assertEqual(request("save", self.req, Origin="http://bad.local")[0], 403)
                self.assertEqual(request("save", dict(**self.req, pid="42"))[0], 400)
                self.assertEqual(self.target.stops, 0)
                self.assertEqual(request("save", self.req)[0], 202)
                self.panel.shutdown()
                self.assertEqual(request("jobs/" + self.req["id"])[1]["status"], "ok")
            finally:
                server.shutdown()


    def test_auto_fire_save_and_toggle(self):
        raw = INITIAL + b"auto_fire: true # shooter\r\n"
        self.file.write_bytes(raw)
        state = self.panel.state()
        self.assertEqual(state["disk"]["auto_fire"], "true")
        # Invalid auto_fire value rejected
        with self.assertRaises(Problem):
            self.panel.submit(
                {
                    "yaw_offset": "-0.8",
                    "pitch_offset": "-1",
                    "auto_fire": "yes",
                    "id": "c" * 32,
                    "instance": state["instance"],
                    "revision": state["revision"],
                }
            )
        # Toggle only auto_fire -> succeeds
        self.panel.submit(
            {
                "yaw_offset": "-0.8",
                "pitch_offset": "-1",
                "auto_fire": "false",
                "id": "d" * 32,
                "instance": state["instance"],
                "revision": state["revision"],
            }
        )
        self.panel.shutdown()
        self.assertEqual(self.panel.latest()["status"], "ok")
        self.assertEqual(self.file.read_bytes(), INITIAL + b"auto_fire: false # shooter\r\n")

if __name__ == "__main__":
    unittest.main()
