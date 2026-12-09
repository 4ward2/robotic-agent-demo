"""Ground one natural-language arm instruction in a single, checkable motion.

The grammar is deliberately small: each instruction maps to exactly one
intent (translate, turn, upright, teach/update/goto a named point, status,
list).  Chinese is the primary grammar; a compact English grammar covers the
same intents.  Anything else raises ``ValueError`` instead of guessing.

Examples::

    向上移动 5 毫米 / 抬高半厘米 / 往左移两厘米 / 按基座向右平移 1 mm
    左转九十度 / 底座向右转 3 度
    记住取料位 / 更新点位 取料位 / 回到取料位 / 点位列表 / 状态 / 垂直朝上展平

    up 5 mm / move left 2 cm / back 0.5 cm / turn right 3 deg
    remember pick / update pick / go to pick / list points / status / upright
"""

from __future__ import annotations

import json
import math
import os
import re
import sqlite3
import unicodedata
from contextlib import closing
from dataclasses import dataclass
from pathlib import Path

from robot_agent import config
from robot_agent.arm import kinematics


@dataclass(frozen=True)
class Intent:
    action: str  # translate | turn | upright | goto | joints | teach | update | list | status
    name: str = ""
    delta_mm: tuple[float, float, float] = (0.0, 0.0, 0.0)
    turn_deg: float = 0.0
    joints_deg: tuple[float, ...] = ()  # absolute target for action="joints"


# Base-frame axes: forward/back = ±X, left/right = ±Y, up/down = ±Z.  "Left"
# and "right" are defined looking along +X with J1 at zero (a fixed base frame,
# independent of the current J1 yaw).
DIRECTIONS = {"前": (0, 1), "后": (0, -1), "左": (1, 1), "右": (1, -1),
              "上": (2, 1), "下": (2, -1)}
ENGLISH_DIRECTIONS = {"forward": "前", "front": "前", "back": "后", "backward": "后",
                      "left": "左", "right": "右", "up": "上", "down": "下"}
VERBS = {"抬高": "上", "升高": "上", "抬升": "上", "降低": "下", "下降": "下",
         "前进": "前", "后退": "后", "raise": "上", "lift": "上", "lower": "下"}
DIGITS = "零一二三四五六七八九"

EXAMPLES = "examples: 向上移动 5 毫米 / 左转 3 度 / 记住取料位 / 回到取料位 / up 5 mm / turn left 3 deg / go to pick"


def direction_key(value: str) -> str:
    """Normalize a Chinese or English direction word to its Chinese key."""
    key = ENGLISH_DIRECTIONS.get(str(value).lower(), value)
    if key not in DIRECTIONS:
        raise ValueError("direction must be one of 前/后/左/右/上/下 or forward/back/left/right/up/down")
    return key


def parse_distance(raw: str) -> float:
    if raw == "半":
        return 0.5
    if raw[0].isascii():
        return float(raw)
    raw = raw.replace("两", "二")
    if "十" in raw:
        tens, ones = raw.split("十")
        return 10 * (DIGITS.index(tens) if tens else 1) + DIGITS.index(ones or "零")
    return DIGITS.index(raw)


def _positive(value: float, what: str) -> float:
    if not math.isfinite(value) or value <= 0:
        raise ValueError(f"{what} must be a finite positive number")
    return value


def _parse_english(text: str) -> Intent | None:
    t = re.sub(r"\s+", " ", text.lower()).strip(" .!")
    if t in ("status", "state", "where are you"):
        return Intent("status")
    if t in ("list points", "points", "list waypoints"):
        return Intent("list")
    if t in ("upright", "stand upright", "point straight up"):
        return Intent("upright")
    match = re.fullmatch(r"(remember|teach|save|update|go to|goto|return to|move to) (?:point |waypoint )?([\w-]{1,32})", t)
    if match:
        verb, name = match.groups()
        action = {"remember": "teach", "teach": "teach", "save": "teach", "update": "update"}.get(verb, "goto")
        return Intent(action, name)
    number = r"([0-9]+(?:\.[0-9]+)?)"
    match = re.fullmatch(rf"(?:turn|rotate) (?:base )?(left|right) {number} ?(?:deg|degrees?|°)", t)
    if match:
        side, amount = match.groups()
        angle = _positive(float(amount), "turn angle")
        return Intent("turn", turn_deg=angle if side == "left" else -angle)
    match = re.fullmatch(
        rf"(?:move |go )?(forward|front|backward|back|left|right|up|down|raise|lift|lower) (?:by )?{number} ?(mm|cm|millimeters?|centimeters?)",
        t,
    )
    if match:
        word, amount, unit = match.groups()
        mm = _positive(float(amount) * (10 if unit.startswith("c") else 1), "distance")
        axis, sign = DIRECTIONS[VERBS.get(word) or ENGLISH_DIRECTIONS[word]]
        delta = [0.0, 0.0, 0.0]
        delta[axis] = sign * mm
        return Intent("translate", delta_mm=tuple(delta))
    return None


def parse(text: str) -> Intent:
    text = unicodedata.normalize("NFKC", text).strip().rstrip("。").strip()
    if text.isascii():
        intent = _parse_english(text)
        if intent is None:
            raise ValueError(f"unrecognized instruction; {EXAMPLES}")
        return intent
    if text in ("状态", "查看状态", "当前位置", "机械臂状态"):
        return Intent("status")
    if text in ("点位列表", "列出点位", "有哪些点位"):
        return Intent("list")
    if text in ("垂直朝上展平", "竖直向上伸直", "竖直朝上伸直", "竖直向上展开"):
        return Intent("upright")
    match = re.fullmatch(r"(记住点位|记住|记录点位|更新点位|回到点位|回到|去点位|去|移动到)\s*([\w-]{1,32})", text)
    if match:
        verb, name = match.groups()
        if re.search("然后|接着|并且", name):
            raise ValueError("one action per instruction")
        action = {"记住": "teach", "记住点位": "teach", "记录点位": "teach", "更新点位": "update"}.get(verb, "goto")
        return Intent(action, name)
    digit = "[一二两三四五六七八九]"
    number = rf"(?:[0-9]+(?:\.[0-9]+)?|{digit}?十{digit}?|{digit}|半)"
    turn = re.fullmatch(rf"(?:请)?(?:底座|基座)?[向往朝]?([左右])转(?:动)?\s*({number})\s*(?:度|°)", text)
    if turn:
        side, amount = turn.groups()
        angle = _positive(parse_distance(amount), "turn angle")
        return Intent("turn", turn_deg=angle if side == "左" else -angle)
    # The neutral base frame is fixed to the installation, independent of joint yaw.
    lateral_frame = r"(?:(?:按回正时的基座|按基座|在\s*XY\s*平面(?:内|上)?)\s*(?=[向往朝]?[左右]))?"
    motion = r"(?:[向往朝]?([前后左右上下])(?:侧|边)?(?:移动|平移|移|走)?|(抬高|升高|抬升|降低|下降|前进|后退))"
    match = re.fullmatch(rf"(?:请)?(?:把末端|末端)?{lateral_frame}{motion}\s*({number})\s*(毫米|厘米|mm|cm)", text, re.I)
    if not match:
        raise ValueError(f"unrecognized instruction; {EXAMPLES}")
    direction, verb, amount, unit = match.groups()
    mm = _positive(parse_distance(amount) * (10 if unit.lower() in ("厘米", "cm") else 1), "distance")
    axis, sign = DIRECTIONS[direction or VERBS[verb]]
    delta = [0.0, 0.0, 0.0]
    delta[axis] = sign * mm
    return Intent("translate", delta_mm=tuple(delta))


# ---------------------------------------------------------------------------
# Taught points
# ---------------------------------------------------------------------------

def waypoint_db() -> Path:
    override = os.environ.get("RA_WAYPOINTS", "").strip()
    return Path(override) if override else config.data_dir() / "waypoints.sqlite3"


def waypoint(intent: Intent, scope: str, current_deg=None):
    """Read/write taught joint poses, scoped per arm endpoint.

    ``teach`` refuses to overwrite, ``update`` refuses to create, ``goto``
    returns the stored joints and ``list`` returns the names.  SQLite
    transactions serialize concurrent writers.
    """
    path = waypoint_db()
    writing = intent.action in ("teach", "update")
    if writing:
        path.parent.mkdir(parents=True, exist_ok=True)
    elif not path.exists():
        if intent.action == "list":
            return []
        raise ValueError(f"point {intent.name!r} has not been taught")
    with closing(sqlite3.connect(path)) as db, db:
        db.execute("CREATE TABLE IF NOT EXISTS poses (controller TEXT, name TEXT, joints TEXT NOT NULL, "
                   "PRIMARY KEY (controller, name))")
        if writing:
            joints = json.dumps([float(q) for q in current_deg], allow_nan=False)
            if intent.action == "teach":
                try:
                    db.execute("INSERT INTO poses VALUES (?, ?, ?)", (scope, intent.name, joints))
                except sqlite3.IntegrityError:
                    raise ValueError(f"point {intent.name!r} already exists; use update to overwrite it") from None
            else:
                updated = db.execute("UPDATE poses SET joints=? WHERE controller=? AND name=?",
                                     (joints, scope, intent.name))
                if not updated.rowcount:
                    raise ValueError(f"point {intent.name!r} has not been taught")
            return None
        if intent.action == "list":
            return [r[0] for r in db.execute("SELECT name FROM poses WHERE controller=? ORDER BY name", (scope,))]
        row = db.execute("SELECT joints FROM poses WHERE controller=? AND name=?",
                         (scope, intent.name)).fetchone()
        if row is None:
            raise ValueError(f"point {intent.name!r} has not been taught")
        return json.loads(row[0])


def translate(current_deg, limits_deg, delta_mm):
    """Orientation-preserving base-frame translation (see ``kinematics.translate``)."""
    return kinematics.translate(current_deg, limits_deg, delta_mm)
