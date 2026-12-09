"""Console log ring buffer.

One record per interesting event (broker connect/disconnect, job start and
finish, chat tool traffic, camera errors).  Records are kept in a bounded
in-memory buffer for ``GET /api/logs`` and mirrored onto the console event bus
as ``{"type": "log", ...}`` so the workbench panel can follow them live.

Nothing here writes to disk and nothing here sees chat credentials: callers
pass a short human-readable line only.
"""

from __future__ import annotations

import threading
import time
from collections import deque
from typing import Any, Callable

CAPACITY = 1000
LEVELS = ("info", "warn", "error")
SOURCES = ("broker", "job", "chat", "camera", "ui")
MAX_TEXT = 2000


class LogRing:
    """Bounded log buffer (newest last) mirrored onto ``publish`` if given."""

    def __init__(self, publish: Callable[[dict], None] | None = None,
                 capacity: int = CAPACITY) -> None:
        self._items: deque[dict[str, Any]] = deque(maxlen=max(1, int(capacity)))
        self._lock = threading.Lock()
        self._publish = publish

    def record(self, level: str, source: str, text: str) -> dict[str, Any]:
        """Append one record and publish it; returns the stored record."""
        record = {
            "type": "log",
            "ts": round(time.time(), 3),
            "level": level if level in LEVELS else "info",
            "source": source if source in SOURCES else "ui",
            "text": str(text)[:MAX_TEXT],
        }
        with self._lock:
            self._items.append(record)
        if self._publish is not None:
            try:
                self._publish(record)
            except Exception:  # noqa: BLE001 - logging must never break the caller
                pass
        return record

    def recent(self, limit: int = 200) -> list[dict[str, Any]]:
        """The newest ``limit`` records, oldest first."""
        try:
            count = int(limit)
        except (TypeError, ValueError):
            count = 200
        count = max(0, min(count, self._items.maxlen or CAPACITY))
        with self._lock:
            items = list(self._items)
        return items[-count:] if count else []

    def clear(self) -> None:
        with self._lock:
            self._items.clear()

    def __len__(self) -> int:
        with self._lock:
            return len(self._items)
