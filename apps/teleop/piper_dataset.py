#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Build an RL / imitation dataset from piper_teleop JSONL logs.

The teleop app writes one JSON object per line.  Episodes are delimited by
R3 arm/disarm, and ZL/ZR triggers mark success/failure.  This script turns a
session log into a compact .npz with:

  obs          [N, 21]  q(6), qd(6), gripper(2), prev_target(6), speed(1)
  action       [N, 6]   absolute target joint angles (deg)
  action_delta [N, 6]   target - measured q (deg)
  reward       [N]      sparse: +1 success, -1 failure, 0 otherwise at terminal
  done         [N]      1 at each episode end
  episode_id   [N]
  timestamp    [N]
  step         [N]
  episode_offsets [E+1]
  episode_lengths [E]

Usage:
  python piper_dataset.py
  python piper_dataset.py --log data/teleop/piper-....jsonl --out data/dataset.npz
  python piper_dataset.py --only-success
"""

from __future__ import annotations

import argparse
import json
import sys
import time
from collections import OrderedDict
from pathlib import Path

import _paths  # noqa: F401  (repo root on sys.path)
from _paths import data_dir

import numpy as np

OBS_SCHEMA = [
    "j1..j6_deg",
    "qd1..qd6_deg_s",
    "gripper_width_m",
    "gripper_force_n",
    "prev_target_j1..j6_deg",
    "speed_level",
]
ACTION_SCHEMA = ["target_j1..j6_deg"]


def app_dir() -> Path:
    """Writable Piper data folder: <RA_DATA_DIR>/piper."""
    path = data_dir() / "piper"
    path.mkdir(parents=True, exist_ok=True)
    return path


def latest_log(path: Path) -> Path:
    if path.is_file():
        return path
    logs = sorted(path.glob("*.jsonl"), key=lambda p: p.stat().st_mtime)
    if not logs:
        raise FileNotFoundError(f"no .jsonl logs under {path}")
    return logs[-1]


def load_events(path: Path) -> list[dict]:
    events = []
    with path.open("r", encoding="utf-8") as fh:
        for line in fh:
            line = line.strip()
            if not line:
                continue
            try:
                events.append(json.loads(line))
            except json.JSONDecodeError:
                continue
    return events


def build_episodes(events: list[dict]) -> "OrderedDict[int, dict]":
    episodes: "OrderedDict[int, dict]" = OrderedDict()
    for event in events:
        kind = event.get("event")
        if kind == "episode_start":
            eid = int(event.get("episode_id") or 0)
            episodes[eid] = {
                "start": event,
                "steps": [],
                "success": None,
                "end": None,
            }
        elif kind == "state":
            eid = int(event.get("episode_id") or 0)
            if eid in episodes:
                episodes[eid]["steps"].append(event)
        elif kind == "label":
            eid = int(event.get("episode_id") or 0)
            if eid in episodes:
                episodes[eid]["success"] = bool(event.get("success"))
        elif kind == "episode_end":
            eid = int(event.get("episode_id") or 0)
            if eid in episodes:
                episodes[eid]["end"] = event
                if event.get("success") is not None:
                    episodes[eid]["success"] = bool(event.get("success"))
    return OrderedDict(sorted(episodes.items()))


def episode_arrays(ep: dict) -> dict | None:
    steps = [s for s in ep["steps"] if s.get("q_deg") and s.get("target_deg")]
    if not steps:
        return None
    q = np.asarray([s["q_deg"] for s in steps], dtype=np.float32)
    target = np.asarray([s["target_deg"] for s in steps], dtype=np.float32)
    ts = np.asarray([float(s.get("ts") or 0.0) for s in steps], dtype=np.float64)
    n = len(steps)
    if q.ndim != 2 or q.shape[1] != 6 or target.shape != q.shape:
        return None

    qd = np.zeros_like(q)
    if n > 1:
        dt = np.diff(ts)
        dt[dt <= 0] = 1.0 / 50.0
        qd[1:] = np.diff(q, axis=0) / dt[:, None]

    grip = np.zeros((n, 2), dtype=np.float32)
    speed = np.zeros((n, 1), dtype=np.float32)
    for i, step in enumerate(steps):
        status = step.get("status") or {}
        g = status.get("gripper") or {}
        grip[i, 0] = float(g.get("value") or 0.0)
        grip[i, 1] = float(g.get("force") or 0.0)
        speed[i, 0] = float(step.get("speed") or 0.0)

    prev_target = np.vstack([target[:1], target[:-1]])
    obs = np.concatenate([q, qd, grip, prev_target, speed], axis=1)

    success = ep.get("success")
    reward = np.zeros(n, dtype=np.float32)
    if success is True:
        reward[-1] = 1.0
    elif success is False:
        reward[-1] = -1.0
    done = np.zeros(n, dtype=np.float32)
    done[-1] = 1.0
    return {
        "obs": obs,
        "q": q,
        "target": target,
        "obs_action_delta": target - q,
        "reward": reward,
        "done": done,
        "timestamp": ts,
        "step": np.asarray([int(s.get("step") or i) for i, s in enumerate(steps)], dtype=np.int64),
        "success": success,
    }


def main() -> int:
    parser = argparse.ArgumentParser(description="Build RL dataset from piper_teleop JSONL")
    parser.add_argument(
        "--log",
        default=str(app_dir() / "data" / "teleop"),
        help="JSONL file or directory (latest file is used)",
    )
    parser.add_argument(
        "--out",
        default=str(app_dir() / "data" / "dataset.npz"),
        help="output .npz path",
    )
    parser.add_argument("--min-steps", type=int, default=5, help="skip shorter episodes")
    parser.add_argument("--only-success", action="store_true", help="keep only success=True episodes")
    args = parser.parse_args()

    log_path = latest_log(Path(args.log))
    events = load_events(log_path)
    episodes = build_episodes(events)
    if not episodes:
        print(f"没有 episode_start 记录：{log_path}")
        print("请用新版 piper_teleop 录制：R3 使能开始，R3 失能结束，ZL/ZR 标记成功/失败。")
        return 2

    chunks = []
    kept = []
    skipped_short = 0
    skipped_failure = 0
    for eid, ep in episodes.items():
        arrays = episode_arrays(ep)
        if arrays is None:
            continue
        if len(arrays["q"]) < args.min_steps:
            skipped_short += 1
            continue
        if args.only_success and arrays["success"] is not True:
            skipped_failure += 1
            continue
        n = len(arrays["q"])
        arrays["episode_id"] = np.full(n, eid, dtype=np.int64)
        chunks.append(arrays)
        kept.append({"episode_id": eid, "steps": n, "success": arrays["success"]})

    if not chunks:
        print("没有满足条件的 episode。")
        print(f"源日志: {log_path}")
        return 3

    def cat(key):
        return np.concatenate([c[key] for c in chunks], axis=0)

    obs = cat("obs")
    action = cat("target")
    action_delta = cat("obs_action_delta")
    reward = cat("reward")
    done = cat("done")
    episode_id = cat("episode_id")
    timestamp = cat("timestamp")
    step = cat("step")
    lengths = np.asarray([len(c["q"]) for c in chunks], dtype=np.int64)
    offsets = np.concatenate([[0], np.cumsum(lengths)]).astype(np.int64)

    out = Path(args.out)
    out.parent.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(
        out,
        obs=obs,
        action=action,
        action_delta=action_delta,
        reward=reward,
        done=done,
        episode_id=episode_id,
        timestamp=timestamp,
        step=step,
        episode_offsets=offsets,
        episode_lengths=lengths,
    )

    success_count = sum(1 for e in kept if e["success"] is True)
    failure_count = sum(1 for e in kept if e["success"] is False)
    unlabeled_count = sum(1 for e in kept if e["success"] is None)
    meta = {
        "created": time.time(),
        "source_log": str(log_path),
        "out": str(out),
        "episodes": len(kept),
        "steps": int(len(obs)),
        "obs_dim": int(obs.shape[1]),
        "action_dim": int(action.shape[1]),
        "obs_schema": OBS_SCHEMA,
        "action_schema": ACTION_SCHEMA,
        "reward": "terminal +1 success / -1 failure / 0 otherwise",
        "success_count": success_count,
        "failure_count": failure_count,
        "unlabeled_count": unlabeled_count,
        "skipped_short": skipped_short,
        "skipped_failure": skipped_failure,
        "min_steps": args.min_steps,
        "only_success": bool(args.only_success),
        "episode_lengths": lengths.tolist(),
        "episode_success": [e["success"] for e in kept],
    }
    meta_path = out.with_suffix(".meta.json")
    meta_path.write_text(json.dumps(meta, ensure_ascii=False, indent=2), encoding="utf-8")

    print(f"log : {log_path}")
    print(f"out : {out}")
    print(f"meta: {meta_path}")
    print(
        f"episodes={len(kept)} steps={len(obs)} obs_dim={obs.shape[1]} "
        f"success={success_count} failure={failure_count} unlabeled={unlabeled_count} "
        f"skipped_short={skipped_short} skipped_failure={skipped_failure}"
    )
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
