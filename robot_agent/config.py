"""Central runtime configuration.

Every network address, device path and data directory is read from the
environment here, so no module hardcodes a lab IP, a user name or a Windows
path.  Import the getters instead of reading ``os.environ`` directly.
"""

from __future__ import annotations

import os
from pathlib import Path


def _env(name: str, default: str) -> str:
    value = os.environ.get(name, "").strip()
    return value or default


# --- arm broker (single owner of the CAN bus, JSON-lines over TCP) ---------
def broker_host() -> str:
    return _env("RA_BROKER_HOST", "127.0.0.1")


def broker_port() -> int:
    return int(_env("RA_BROKER_PORT", "7789"))


# --- camera service (NRC1 frame protocol over TCP) --------------------------
def camera_host() -> str:
    return _env("RA_CAMERA_HOST", "127.0.0.1")


def camera_port() -> int:
    return int(_env("RA_CAMERA_PORT", "7777"))


def orbbec_sdk_dir() -> Path | None:
    """Folder that contains ``OrbbecSDK.dll`` (Orbbec SDK v1.x).

    The SDK binary is proprietary and is never shipped with this repository;
    install OrbbecSDK / OrbbecViewer v1.10.x yourself and point this at it.
    """
    value = os.environ.get("ORBBEC_SDK_DIR", "").strip()
    return Path(value) if value else None


# --- CAN adapter --------------------------------------------------------------
def can_interface() -> str:
    """python-can interface name used by pyAgxArm (agx_cando, gs_usb, socketcan...)."""
    return _env("RA_CAN_INTERFACE", "agx_cando")


def can_channel() -> str:
    return _env("RA_CAN_CHANNEL", "0")


def can_bitrate() -> int:
    return int(_env("RA_CAN_BITRATE", "1000000"))


# --- local data -----------------------------------------------------------------
def data_dir() -> Path:
    """Writable folder for logs, taught points, object memory and captures."""
    path = Path(_env("RA_DATA_DIR", str(Path.home() / ".robot_agent")))
    path.mkdir(parents=True, exist_ok=True)
    return path


def models_dir() -> Path:
    """Folder with optional vision model weights (never committed)."""
    return Path(_env("RA_MODELS_DIR", str(Path(__file__).resolve().parents[1] / "models")))
