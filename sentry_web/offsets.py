"""Read YAML source spans. Never serialize the rest of the robot configuration."""

import hashlib
import os
import re
import stat
import tempfile
from dataclasses import dataclass
from decimal import Decimal
from pathlib import Path

import yaml

AXES = ("yaw_offset", "pitch_offset")
AUTO_FIRE = "auto_fire"
REQUIRED = (
    "com_port",
    "fire_thresh",
    "max_yaw_acc",
    "Q_yaw",
    "R_yaw",
    "max_pitch_acc",
    "Q_pitch",
    "R_pitch",
    "decision_speed",
    "high_speed_delay_time",
    "low_speed_delay_time",
)
NUMBER = re.compile(r"[+-]?(?:[0-9]+(?:\.[0-9]*)?|\.[0-9]+)")


class Problem(Exception):
    def __init__(self, message, status=400):
        super().__init__(message)
        self.status = status


def decimal(value):
    if not isinstance(value, str) or len(value) > 40 or not NUMBER.fullmatch(value):
        raise Problem("请输入有效的十进制角度，最多 40 个字符。")
    return Decimal(value)


def boolean(value):
    if not isinstance(value, str) or value not in ("true", "false"):
        raise Problem("auto_fire 仅支持 true 或 false。")
    return value


def validate(data, limits):
    result = {}
    for axis in AXES:
        value = decimal(data[axis])
        low, high = limits[axis]
        if not decimal(low) <= value <= decimal(high):
            raise Problem(f"{axis} 应在 {low}° 到 {high}° 之间。")
        result[axis] = format(value, "f")
    if AUTO_FIRE in data:
        result[AUTO_FIRE] = boolean(data[AUTO_FIRE])
    return result


@dataclass
class Document:
    raw: bytes
    values: dict
    spans: dict
    keys: set

    @property
    def revision(self):
        return hashlib.sha256(self.raw).hexdigest()

    @classmethod
    def parse(cls, raw):
        try:
            text = raw.decode("utf-8")
            root = yaml.compose(text, Loader=yaml.SafeLoader)
        except (UnicodeError, yaml.YAMLError, RecursionError) as exc:
            raise Problem("请检查 YAML 编码与语法，仅支持一份 UTF-8 文档。") from exc
        if not isinstance(root, yaml.MappingNode):
            raise Problem("YAML 顶层应是键值表。")
        values, spans, keys = {}, {}, set()
        for key, node in root.value:
            if not isinstance(key, yaml.ScalarNode):
                raise Problem("不支持复合 YAML 键。")
            name = key.value
            if node.tag != "tag:yaml.org,2002:null":
                keys.add(name)
            if name not in AXES and name != AUTO_FIRE:
                continue
            if name in values:
                raise Problem(f"顶层 {name} 重复，已禁止写入。")
            start, end = node.start_mark.index, node.end_mark.index
            token = text[start:end]
            if name == AUTO_FIRE:
                if (
                    not isinstance(node, yaml.ScalarNode)
                    or node.style
                    or node.tag != "tag:yaml.org,2002:bool"
                    or start < key.end_mark.index
                    or token != node.value
                    or token.lower() not in ("true", "false")
                ):
                    raise Problem("auto_fire 必须是 true 或 false，不支持引号、标签或别名。")
                values[name] = token.lower()
                spans[name] = (start, end)
                continue
            if (
                not isinstance(node, yaml.ScalarNode)
                or node.style
                or start < key.end_mark.index
                or token != node.value
                or not NUMBER.fullmatch(token)
                or len(token) > 40
            ):
                raise Problem(f"{name} 必须是普通十进制数字，不支持引号、标签或别名。")
            values[name] = token
            spans[name] = (start, end)
        for name in AXES:
            if name not in values:
                raise Problem(f"缺少顶层 {name}。")
        return cls(raw, values, spans, keys)

    def replace(self, values):
        text = self.raw.decode("utf-8")
        edits = []
        for axis in AXES:
            if decimal(self.values[axis]) != decimal(values[axis]):
                edits.append((self.spans[axis], values[axis]))
        if AUTO_FIRE in values:
            if AUTO_FIRE not in self.spans:
                raise Problem("配置中缺少顶层 auto_fire，无法切换自动开火。")
            if self.values[AUTO_FIRE] != values[AUTO_FIRE]:
                edits.append((self.spans[AUTO_FIRE], values[AUTO_FIRE]))
        for (start, end), replacement in sorted(edits, key=lambda item: item[0][0], reverse=True):
            text = text[:start] + replacement + text[end:]
        candidate = Document.parse(text.encode("utf-8"))
        if any(decimal(candidate.values[k]) != decimal(values[k]) for k in AXES):
            raise Problem("候选文件复读失败。")
        if AUTO_FIRE in values and candidate.values.get(AUTO_FIRE) != values[AUTO_FIRE]:
            raise Problem("候选文件复读失败。")
        return candidate


class Config:
    def __init__(self, root):
        self.link = root / "configs" / "sentry.yaml"
        self.path = self.link.resolve()

    def read(self):
        if self.link.resolve() != self.path or not self.path.is_file():
            raise Problem("配置不存在或链接目标已改变，请核对工作目录后重新打开面板。", 409)
        return Document.parse(self.path.read_bytes())

    def check(self, revision):
        if self.read().revision != revision:
            raise Problem("配置已改变，请核对最新磁盘值后重新提交。", 409)

    def stage(self, doc):
        info = self.path.stat()
        if not os.access(self.path, os.W_OK) or info.st_nlink != 1:
            raise Problem("配置不可写或有多个硬链接。")
        fd, name = tempfile.mkstemp(prefix=".sentry-", suffix=".tmp", dir=self.path.parent)
        path = Path(name)
        try:
            with os.fdopen(fd, "wb") as f:
                if hasattr(os, "fchown"):
                    os.fchown(f.fileno(), info.st_uid, info.st_gid)
                    os.fchmod(f.fileno(), stat.S_IMODE(info.st_mode))
                f.write(doc.raw)
                f.flush()
                os.fsync(f.fileno())
            if path.read_bytes() != doc.raw:
                raise Problem("临时文件复读失败。")
            return path
        except Exception:
            path.unlink(missing_ok=True)
            raise

    def install(self, staged, expected, new):
        self.check(expected.revision)
        os.replace(staged, self.path)
        if hasattr(os, "O_DIRECTORY"):
            fd = os.open(self.path.parent, os.O_RDONLY | os.O_DIRECTORY)
            try:
                os.fsync(fd)
            finally:
                os.close(fd)
        self.check(new.revision)
