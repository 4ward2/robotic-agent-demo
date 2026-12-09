"""Make ``robot_agent`` importable when the teleop scripts run from this folder.

Every script in ``apps/teleop`` imports this module first; it puts the
repository root on ``sys.path`` (a no-op after ``pip install -e .``) and
re-exports the shared configuration.
"""

from __future__ import annotations

import sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
REPO_DIR = HERE.parents[1]
for _path in (str(HERE), str(REPO_DIR)):
    if _path not in sys.path:
        sys.path.insert(0, _path)

from robot_agent import config  # noqa: E402


def data_dir() -> Path:
    """Writable per-user data folder (RA_DATA_DIR, default ~/.robot_agent)."""
    return config.data_dir()
