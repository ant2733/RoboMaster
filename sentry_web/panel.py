"""Persistent presets and serialized, recoverable save jobs."""

import hashlib
import json
import logging
import os
import re
import sqlite3
import threading
import time
from contextlib import contextmanager

from offsets import AUTO_FIRE, AXES, REQUIRED, Config, Problem, validate
from target import Target

logger = logging.getLogger(__name__)


def fields(data, *keys, optional=()):
    required = set(keys)
    allowed = required | set(optional)
    if (
        type(data) is not dict
        or not required.issubset(data)
        or not set(data).issubset(allowed)
        or any(not isinstance(v, str) for v in data.values())
    ):
        raise Problem("请求字段或格式不正确。")


class Panel:
    def __init__(self, root, data, limits, required=REQUIRED, target=None):
        self.config = Config(root)
        self.limits = limits
        self.required = required
        self.data = data
        self.target = target or Target(root, data)
        self.lock = threading.Lock()
        self.worker = None
        self.closing = False
        self.backups = data / "backups"
        self.backups.mkdir(mode=0o700, parents=True, exist_ok=True)
        with self.db() as db:
            db.executescript("""
                CREATE TABLE IF NOT EXISTS presets(
                  name TEXT PRIMARY KEY, yaw_offset TEXT, pitch_offset TEXT, stamp INTEGER);
                CREATE TABLE IF NOT EXISTS jobs(
                  id TEXT PRIMARY KEY, fingerprint TEXT, stage TEXT, message TEXT,
                  status TEXT, created INTEGER);
                UPDATE jobs SET status='error', message='上次操作中断，请核对文件和进程。中断阶段为 ' || stage
                  WHERE status='running';
            """)

    @contextmanager
    def db(self):
        con = sqlite3.connect(self.data / "panel.sqlite")
        con.row_factory = sqlite3.Row
        try:
            with con:
                yield con
        finally:
            con.close()

    def preset(self, action, data):
        keys = [] if action == "delete" else list(AXES)
        fields(data, "name", *keys, *([] if action == "create" else ["version"]))
        name = data["name"].strip()
        if not 1 <= len(name) <= 32 or not name.isprintable():
            raise Problem("名称需要 1 至 32 个可见字符。")
        with self.db() as db:
            db.execute("BEGIN IMMEDIATE")
            old = db.execute("SELECT stamp FROM presets WHERE name=?", (name,)).fetchone()
            if action == "create":
                if old:
                    raise Problem("同名预设已存在，请改名或选择覆盖。", 409)
            elif not old or str(old["stamp"]) != data["version"]:
                raise Problem("该预设已被修改，请刷新后再试。", 409)
            if action == "delete":
                db.execute("DELETE FROM presets WHERE name=?", (name,))
            else:
                values = validate(data, self.limits)
                db.execute(
                    "INSERT OR REPLACE INTO presets VALUES (?,?,?,?)",
                    (name, values["yaw_offset"], values["pitch_offset"], time.time_ns()),
                )
        return {"ok": True}

    def latest(self, job_id=None):
        with self.db() as db:
            row = db.execute(
                "SELECT id,stage,message,status,created FROM jobs "
                + ("WHERE id=?" if job_id else "ORDER BY rowid DESC LIMIT 1"),
                (job_id,) if job_id else (),
            ).fetchone()
        if not row:
            return None
        result = dict(row)
        backup = self.backups / f"{row['id']}.yaml"
        if row["status"] == "error" and backup.exists():
            result["backup"] = f"data/backups/{backup.name}"
        return result

    def ready(self, doc, identity):
        if not identity:
            raise Problem("未运行，请先使用原命令启动。")
        missing = [k for k in self.required if k not in doc.keys]
        if missing:
            raise Problem("配置缺少必需字段 " + "、".join(missing))
        if not os.access(self.config.path.parent, os.W_OK | os.X_OK):
            raise Problem("配置目录不可写。")
        self.target.environment(identity)

    def state(self):
        with self.db() as db:
            presets = [
                dict(r)
                for r in db.execute(
                    "SELECT name,yaw_offset,pitch_offset,CAST(stamp AS TEXT) AS version "
                    "FROM presets ORDER BY stamp DESC"
                )
            ]
        state = {
            "limits": self.limits,
            "presets": presets,
            "path": str(self.config.link),
            "disk": None,
            "revision": None,
            "instance": None,
            "reason": "",
            "job": self.latest(),
        }
        try:
            doc = self.config.read()
            state.update(disk=doc.values, revision=doc.revision)
            identity = self.target.scan()
            state["instance"] = identity
            self.ready(doc, identity)
        except Problem as exc:
            state["reason"] = str(exc)
        except OSError:
            state["reason"] = "无法读取配置或进程信息，请核对上位机权限。"
        return state

    def submit(self, data):
        fields(data, *AXES, "id", "revision", "instance", optional=(AUTO_FIRE,))
        job = data["id"]
        if not re.fullmatch("[0-9a-f]{32}", job):
            raise Problem("请求编号格式错误。")
        values = validate(data, self.limits)
        fingerprint = hashlib.sha256(json.dumps(data, sort_keys=True).encode()).hexdigest()
        with self.lock:
            with self.db() as db:
                old = db.execute("SELECT fingerprint FROM jobs WHERE id=?", (job,)).fetchone()
                if old:
                    if old[0] != fingerprint:
                        raise Problem("请求编号已用于其他操作。", 409)
                    return self.latest(job)
                if self.closing or (self.worker and self.worker.is_alive()):
                    raise Problem("正在切换或关闭，请稍后重试。", 409)
                doc = self.config.read()
                if doc.revision != data["revision"]:
                    raise Problem("配置已改变，请核对最新磁盘值。", 409)
                identity = self.target.scan()
                if not identity or identity != data["instance"]:
                    raise Problem("目标进程已改变，请重新核对。", 409)
                self.ready(doc, identity)
                new = doc.replace(values)
                if new.raw == doc.raw:
                    raise Problem("配置没有变化。")
                db.execute(
                    "INSERT INTO jobs VALUES (?,?,?,?,?,?)",
                    (job, fingerprint, "准备备份", "", "running", int(time.time())),
                )
            self.worker = threading.Thread(
                target=self._run,
                args=(job, doc, new, identity),
                daemon=False,
                name="save-and-restart",
            )
            self.worker.start()
            return self.latest(job)

    def shutdown(self):
        with self.lock:
            self.closing = True
        if self.worker:
            self.worker.join()

    def _progress(self, job, stage, status="running", message=""):
        with self.db() as db:
            db.execute(
                "UPDATE jobs SET stage=?,status=?,message=? WHERE id=?",
                (stage, status, message, job),
            )

    def _run(self, job, old, new, identity):
        staged = None
        try:
            with (self.backups / f"{job}.yaml").open("xb") as f:
                f.write(old.raw)
                f.flush()
                os.fsync(f.fileno())
            staged = self.config.stage(new)
            self._progress(job, "等待原程序退出")
            self.config.check(old.revision)
            env = self.target.stop(identity)
            try:
                self._progress(job, "写入配置")
                self.target.ensure_idle()
                self.config.install(staged, old, new)
                self._progress(job, "启动并检查新进程")
                self.config.check(new.revision)
                code = self.target.launch(env, identity)
                self.config.check(new.revision)
                if code == 0:
                    self._progress(job, "已退出", "stopped", "配置已保存，新进程已正常退出。")
                    return
                if code is not None:
                    raise Problem(f"启动失败，退出码 {code}。")
            except Exception as exc:
                logger.exception("Switch failed")
                self._progress(job, "核对原配置")
                reason = str(exc) if isinstance(exc, Problem) else "写入或启动失败。"
                self._progress(
                    job, "切换失败", "error", reason + self._recover(old, new, env, identity)
                )
                return
            self._progress(job, "完成", "ok", "配置已保存，新进程运行中。")
            self._prune()
        except Exception as exc:
            logger.exception("Job failed")
            message = (
                str(exc) if isinstance(exc, Problem) else "操作失败，请检查文件权限及面板终端。"
            )
            self._progress(job, "操作失败", "error", message)
        finally:
            if staged:
                staged.unlink(missing_ok=True)

    def _recover(self, old, new, env, identity):
        restored = False
        try:
            self.target.ensure_idle()
            current = self.config.read()
            if current.raw == new.raw:
                temp = self.config.stage(old)
                try:
                    self.target.ensure_idle()
                    self.config.install(temp, new, old)
                finally:
                    temp.unlink(missing_ok=True)
            self.config.check(old.revision)
            restored = True
            if self.target.launch(env, identity) is None:
                return "已恢复原配置，原程序运行中。"
        except Exception:
            logger.exception("Recovery stopped")
        if restored:
            return "文件已恢复，未确认原程序运行。请检查 data/program.log。"
        return "文件或进程状态不明确，已停止自动恢复，请核对备份。"

    def _prune(self):
        with self.db() as db:
            stale = db.execute(
                "SELECT id FROM jobs WHERE status IN ('ok','stopped') "
                "ORDER BY rowid DESC LIMIT -1 OFFSET 20"
            ).fetchall()
            for row in stale:
                try:
                    (self.backups / f"{row[0]}.yaml").unlink(missing_ok=True)
                except OSError:
                    logger.warning("Could not prune backup %s", row[0])
