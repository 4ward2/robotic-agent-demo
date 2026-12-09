"""Minimal ctypes binding for the Orbbec SDK v1 C API (DaBai DC1).

Works with the runtime library of Orbbec SDK v1.10.x (the same binary ships
with OrbbecViewer v1.10.37).  The SDK binary is proprietary and is NOT part of
this repository: install it yourself, then set ORBBEC_SDK_DIR (or pass
sdk_dir to OrbbecSDK()) to the folder containing OrbbecSDK.dll on Windows or
libOrbbecSDK.so on Linux.  See docs/orbbec-setup.md.

Importing this module never touches the SDK; only OrbbecSDK() loads it.

Only the subset needed to enumerate devices and pull depth / IR / color
frames is bound here.  Every call checks the ob_error out-parameter.
"""
from __future__ import annotations

import ctypes
import os
import sys
from ctypes import (
    POINTER,
    byref,
    c_bool,
    c_char_p,
    c_float,
    c_int,
    c_uint32,
    c_uint64,
    c_void_p,
)

import numpy as np

# ---------------------------------------------------------------------------
# enums (ObTypes.h)
# ---------------------------------------------------------------------------
OB_SENSOR_IR = 1
OB_SENSOR_COLOR = 2
OB_SENSOR_DEPTH = 3

OB_FORMAT_YUYV = 0
OB_FORMAT_YUY2 = 1
OB_FORMAT_UYVY = 2
OB_FORMAT_NV12 = 3
OB_FORMAT_NV21 = 4
OB_FORMAT_MJPG = 5
OB_FORMAT_Y16 = 8
OB_FORMAT_Y8 = 9
OB_FORMAT_Y10 = 10
OB_FORMAT_Y11 = 11
OB_FORMAT_Y12 = 12
OB_FORMAT_RGB = 22
OB_FORMAT_BGR = 23
OB_FORMAT_Z16 = 28

OB_ALIGN_DISABLE = 0
OB_ALIGN_D2C_HW = 1
OB_ALIGN_D2C_SW = 2

OB_PROFILE_DEFAULT = 0

OB_FORMAT_NAMES = {
    OB_FORMAT_YUYV: "YUYV",
    OB_FORMAT_YUY2: "YUY2",
    OB_FORMAT_UYVY: "UYVY",
    OB_FORMAT_NV12: "NV12",
    OB_FORMAT_NV21: "NV21",
    OB_FORMAT_MJPG: "MJPG",
    OB_FORMAT_Y16: "Y16",
    OB_FORMAT_Y8: "Y8",
    OB_FORMAT_Y10: "Y10",
    OB_FORMAT_Y11: "Y11",
    OB_FORMAT_Y12: "Y12",
    OB_FORMAT_RGB: "RGB",
    OB_FORMAT_BGR: "BGR",
    OB_FORMAT_Z16: "Z16",
}
FORMAT_IDS = {v: k for k, v in OB_FORMAT_NAMES.items()}

SENSOR_NAMES = {
    OB_SENSOR_IR: "IR",
    OB_SENSOR_COLOR: "COLOR",
    OB_SENSOR_DEPTH: "DEPTH",
}


class ObError(RuntimeError):
    pass


# ---------------------------------------------------------------------------
# camera parameter structs (ObTypes.h) — returned by value
# ---------------------------------------------------------------------------
class OBCameraIntrinsic(ctypes.Structure):
    _fields_ = [
        ("fx", c_float),
        ("fy", c_float),
        ("cx", c_float),
        ("cy", c_float),
        ("width", ctypes.c_int16),
        ("height", ctypes.c_int16),
    ]


class OBCameraDistortion(ctypes.Structure):
    _fields_ = [(n, c_float) for n in ("k1", "k2", "k3", "k4", "k5", "k6", "p1", "p2")]


class OBExtrinsic(ctypes.Structure):
    _fields_ = [("rot", c_float * 9), ("trans", c_float * 3)]


class OBCameraParam(ctypes.Structure):
    _fields_ = [
        ("depthIntrinsic", OBCameraIntrinsic),
        ("rgbIntrinsic", OBCameraIntrinsic),
        ("depthDistortion", OBCameraDistortion),
        ("rgbDistortion", OBCameraDistortion),
        ("transform", OBExtrinsic),
        ("isMirrored", c_bool),
    ]


class OBIntPropertyRange(ctypes.Structure):
    _fields_ = [
        ("cur", ctypes.c_int32),
        ("max", ctypes.c_int32),
        ("min", ctypes.c_int32),
        ("step", ctypes.c_int32),
        ("default", ctypes.c_int32),
    ]


def _default_sdk_dir() -> str:
    from robot_agent.config import orbbec_sdk_dir

    path = orbbec_sdk_dir()
    if path is None:
        raise FileNotFoundError(
            "Orbbec SDK not configured: set ORBBEC_SDK_DIR to the folder that "
            "contains OrbbecSDK.dll (Windows) or libOrbbecSDK.so (Linux). "
            "Install Orbbec SDK / OrbbecViewer v1.10.x first; see docs/orbbec-setup.md. "
            "No camera? Use `python -m robot_agent.camera.replay_service` instead."
        )
    return str(path)


def _library_name() -> str:
    if os.name == "nt":
        return "OrbbecSDK.dll"
    if sys.platform == "darwin":
        return "libOrbbecSDK.dylib"
    return "libOrbbecSDK.so"


class OrbbecSDK:
    def __init__(self, sdk_dir: str | None = None):
        self.sdk_dir = os.path.abspath(sdk_dir or _default_sdk_dir())
        dll = os.path.join(self.sdk_dir, _library_name())
        if not os.path.isfile(dll):
            raise FileNotFoundError(
                f"{_library_name()} not found in {self.sdk_dir}; check ORBBEC_SDK_DIR "
                "(see docs/orbbec-setup.md)"
            )
        if os.name == "nt":
            # Keep the cookie alive for the process lifetime so dependent DLLs resolve.
            self._dll_dir_cookie = os.add_dll_directory(self.sdk_dir)
            self.dll = ctypes.WinDLL(dll)
        else:
            self._dll_dir_cookie = None
            self.dll = ctypes.CDLL(dll)
        self._bind()

    # -- plumbing ---------------------------------------------------------
    def _fn(self, name, restype, argtypes):
        f = getattr(self.dll, name)
        f.restype = restype
        f.argtypes = argtypes
        return f

    def _bind(self):
        P = c_void_p
        PP = POINTER(c_void_p)
        self.ob_create_context = self._fn("ob_create_context", P, [PP])
        self.ob_query_device_list = self._fn("ob_query_device_list", P, [P, PP])
        self.ob_delete_context = self._fn("ob_delete_context", None, [P, PP])
        self.ob_set_logger_severity = self._fn(
            "ob_set_logger_severity", None, [c_int, PP]
        )
        self.ob_delete_device_list = self._fn("ob_delete_device_list", None, [P, PP])
        self.ob_delete_device = self._fn("ob_delete_device", None, [P, PP])
        self.ob_device_set_int_property = self._fn(
            "ob_device_set_int_property", None, [P, c_int, ctypes.c_int32, PP]
        )
        self.ob_device_get_int_property = self._fn(
            "ob_device_get_int_property", ctypes.c_int32, [P, c_int, PP]
        )
        self.ob_device_get_int_property_range = self._fn(
            "ob_device_get_int_property_range", OBIntPropertyRange, [P, c_int, PP]
        )
        self.ob_device_set_bool_property = self._fn(
            "ob_device_set_bool_property", None, [P, c_int, c_bool, PP]
        )
        self.ob_device_get_bool_property = self._fn(
            "ob_device_get_bool_property", c_bool, [P, c_int, PP]
        )

        self.ob_device_list_device_count = self._fn(
            "ob_device_list_device_count", c_uint32, [P, PP]
        )
        self.ob_device_list_get_device_name = self._fn(
            "ob_device_list_get_device_name", c_char_p, [P, c_uint32, PP]
        )
        self.ob_device_list_get_device_pid = self._fn(
            "ob_device_list_get_device_pid", c_int, [P, c_uint32, PP]
        )
        self.ob_device_list_get_device_vid = self._fn(
            "ob_device_list_get_device_vid", c_int, [P, c_uint32, PP]
        )
        self.ob_device_list_get_device_serial_number = self._fn(
            "ob_device_list_get_device_serial_number", c_char_p, [P, c_uint32, PP]
        )
        self.ob_device_list_get_device_connection_type = self._fn(
            "ob_device_list_get_device_connection_type", c_char_p, [P, c_uint32, PP]
        )
        self.ob_device_list_get_device = self._fn(
            "ob_device_list_get_device", P, [P, c_uint32, PP]
        )
        self.ob_device_list_get_device_by_serial_number = self._fn(
            "ob_device_list_get_device_by_serial_number", P, [P, c_char_p, PP]
        )

        self.ob_create_pipeline_with_device = self._fn(
            "ob_create_pipeline_with_device", P, [P, PP]
        )
        self.ob_delete_pipeline = self._fn("ob_delete_pipeline", None, [P, PP])
        self.ob_pipeline_get_stream_profile_list = self._fn(
            "ob_pipeline_get_stream_profile_list", P, [P, c_int, PP]
        )
        self.ob_pipeline_start_with_config = self._fn(
            "ob_pipeline_start_with_config", None, [P, P, PP]
        )
        self.ob_pipeline_stop = self._fn("ob_pipeline_stop", None, [P, PP])
        self.ob_pipeline_enable_frame_sync = self._fn(
            "ob_pipeline_enable_frame_sync", None, [P, PP]
        )
        self.ob_pipeline_wait_for_frameset = self._fn(
            "ob_pipeline_wait_for_frameset", P, [P, c_uint32, PP]
        )
        self.ob_pipeline_get_camera_param = self._fn(
            "ob_pipeline_get_camera_param", OBCameraParam, [P, PP]
        )

        self.ob_create_config = self._fn("ob_create_config", P, [PP])
        self.ob_delete_config = self._fn("ob_delete_config", None, [P, PP])
        self.ob_config_enable_stream = self._fn(
            "ob_config_enable_stream", None, [P, P, PP]
        )
        self.ob_config_set_align_mode = self._fn(
            "ob_config_set_align_mode", None, [P, c_int, PP]
        )
        self.ob_config_set_depth_scale_require = self._fn(
            "ob_config_set_depth_scale_require", None, [P, c_bool, PP]
        )

        self.ob_stream_profile_list_count = self._fn(
            "ob_stream_profile_list_count", c_uint32, [P, PP]
        )
        self.ob_stream_profile_list_get_profile = self._fn(
            "ob_stream_profile_list_get_profile", P, [P, c_int, PP]
        )
        self.ob_stream_profile_list_get_video_stream_profile = self._fn(
            "ob_stream_profile_list_get_video_stream_profile",
            P,
            [P, c_int, c_int, c_int, c_int, PP],
        )
        self.ob_delete_stream_profile_list = self._fn(
            "ob_delete_stream_profile_list", None, [P, PP]
        )
        self.ob_delete_stream_profile = self._fn(
            "ob_delete_stream_profile", None, [P, PP]
        )
        self.ob_stream_profile_format = self._fn(
            "ob_stream_profile_format", c_int, [P, PP]
        )
        self.ob_stream_profile_type = self._fn("ob_stream_profile_type", c_int, [P, PP])
        self.ob_video_stream_profile_width = self._fn(
            "ob_video_stream_profile_width", c_uint32, [P, PP]
        )
        self.ob_video_stream_profile_height = self._fn(
            "ob_video_stream_profile_height", c_uint32, [P, PP]
        )
        self.ob_video_stream_profile_fps = self._fn(
            "ob_video_stream_profile_fps", c_uint32, [P, PP]
        )

        self.ob_frameset_depth_frame = self._fn(
            "ob_frameset_depth_frame", P, [P, PP]
        )
        self.ob_frameset_color_frame = self._fn(
            "ob_frameset_color_frame", P, [P, PP]
        )
        self.ob_frameset_ir_frame = self._fn("ob_frameset_ir_frame", P, [P, PP])
        self.ob_delete_frame = self._fn("ob_delete_frame", None, [P, PP])
        self.ob_frame_data = self._fn("ob_frame_data", P, [P, PP])
        self.ob_frame_data_size = self._fn("ob_frame_data_size", c_uint32, [P, PP])
        self.ob_frame_format = self._fn("ob_frame_format", c_int, [P, PP])
        self.ob_frame_get_type = self._fn("ob_frame_get_type", c_int, [P, PP])
        self.ob_frame_index = self._fn("ob_frame_index", c_uint64, [P, PP])
        self.ob_frame_time_stamp = self._fn("ob_frame_time_stamp", c_uint64, [P, PP])
        self.ob_frame_system_time_stamp = self._fn(
            "ob_frame_system_time_stamp", c_uint64, [P, PP]
        )
        self.ob_video_frame_width = self._fn(
            "ob_video_frame_width", c_uint32, [P, PP]
        )
        self.ob_video_frame_height = self._fn(
            "ob_video_frame_height", c_uint32, [P, PP]
        )
        self.ob_depth_frame_get_value_scale = self._fn(
            "ob_depth_frame_get_value_scale", c_float, [P, PP]
        )

        self.ob_error_message = self._fn(
            "ob_error_message", c_char_p, [c_void_p]
        )
        self.ob_error_function = self._fn(
            "ob_error_function", c_char_p, [c_void_p]
        )
        self.ob_error_args = self._fn("ob_error_args", c_char_p, [c_void_p])
        self.ob_delete_error = self._fn("ob_delete_error", None, [c_void_p])

    def _new_error(self):
        return c_void_p()

    def check(self, err):
        if not err:
            return
        try:
            fn = (self.ob_error_function(err) or b"?").decode("utf-8", "replace")
            args = (self.ob_error_args(err) or b"").decode("utf-8", "replace")
            msg = (self.ob_error_message(err) or b"").decode("utf-8", "replace")
        finally:
            self.ob_delete_error(err)
        raise ObError(f"{fn}({args}): {msg}")

    def set_log_level(self, severity: int = 3):
        """0=debug,1=info,2=warn,3=error,4=fatal,5=off."""
        err = self._new_error()
        self.ob_set_logger_severity(severity, byref(err))
        self.check(err)

    # -- high level -------------------------------------------------------
    def list_devices(self) -> list[dict]:
        err = self._new_error()
        ctx = self.ob_create_context(byref(err))
        self.check(err)
        try:
            err = self._new_error()
            lst = self.ob_query_device_list(ctx, byref(err))
            self.check(err)
            try:
                err = self._new_error()
                count = self.ob_device_list_device_count(lst, byref(err))
                self.check(err)
                out = []
                for i in range(count):
                    def s(fn, *a):
                        e = self._new_error()
                        v = fn(*a, byref(e))
                        self.check(e)
                        return v.decode("utf-8", "replace") if v else ""

                    out.append(
                        {
                            "index": i,
                            "name": s(self.ob_device_list_get_device_name, lst, i),
                            "serial": s(
                                self.ob_device_list_get_device_serial_number, lst, i
                            ),
                            "pid": self._dev_int(
                                self.ob_device_list_get_device_pid, lst, i
                            ),
                            "vid": self._dev_int(
                                self.ob_device_list_get_device_vid, lst, i
                            ),
                            "connection": s(
                                self.ob_device_list_get_device_connection_type, lst, i
                            ),
                        }
                    )
                return out
            finally:
                err = self._new_error()
                self.ob_delete_device_list(lst, byref(err))
                self.check(err)
        finally:
            err = self._new_error()
            self.ob_delete_context(ctx, byref(err))
            self.check(err)

    def _dev_int(self, fn, lst, i):
        err = self._new_error()
        v = fn(lst, i, byref(err))
        self.check(err)
        return v


class OrbbecCamera:
    """One pipeline, three sensors, blocking pull."""

    def __init__(self, sdk: OrbbecSDK, serial: str | None = None, index: int = 0):
        self.sdk = sdk
        self.index = index
        self.ctx = None
        self.dev_list = None
        self.dev = None
        self.pipeline = None
        self.config = None
        self.profile_lists: dict[int, int] = {}
        self.profiles: dict[int, int] = {}
        self.profile_info: dict[int, dict] = {}
        self.running = False
        self._open(serial)

    def _call(self, fn, *args):
        err = self.sdk._new_error()
        r = fn(*args, byref(err))
        self.sdk.check(err)
        return r

    def _open(self, serial: str | None):
        s = self.sdk
        self.ctx = self._call(s.ob_create_context)
        self.dev_list = self._call(s.ob_query_device_list, self.ctx)
        count = self._call(s.ob_device_list_device_count, self.dev_list)
        if count == 0:
            raise ObError("no Orbbec device found (is the camera plugged in?)")
        if self.index < 0 or self.index >= count:
            raise ObError(f"device index {self.index} out of range (found {count})")

        if serial:
            self.dev = self._call(
                s.ob_device_list_get_device_by_serial_number,
                self.dev_list,
                serial.encode(),
            )
        else:
            self.dev = self._call(s.ob_device_list_get_device, self.dev_list, self.index)
        if not self.dev:
            raise ObError("failed to create device")

        self.pipeline = self._call(s.ob_create_pipeline_with_device, self.dev)

        for sensor in (OB_SENSOR_DEPTH, OB_SENSOR_IR, OB_SENSOR_COLOR):
            try:
                pl = self._call(
                    s.ob_pipeline_get_stream_profile_list, self.pipeline, sensor
                )
            except ObError:
                # Sensor not present on this model.
                continue
            if pl:
                self.profile_lists[sensor] = pl

    def list_profiles(self, sensor: int) -> list[dict]:
        s = self.sdk
        pl = self.profile_lists.get(sensor)
        if not pl:
            return []
        n = self._call(s.ob_stream_profile_list_count, pl)
        out = []
        for i in range(n):
            p = self._call(s.ob_stream_profile_list_get_profile, pl, i)
            if not p:
                continue
            try:
                fmt = self._call(s.ob_stream_profile_format, p)
                out.append(
                    {
                        "index": i,
                        "width": self._call(s.ob_video_stream_profile_width, p),
                        "height": self._call(s.ob_video_stream_profile_height, p),
                        "fps": self._call(s.ob_video_stream_profile_fps, p),
                        "format": OB_FORMAT_NAMES.get(fmt, str(fmt)),
                    }
                )
            finally:
                self._call(s.ob_delete_stream_profile, p)
        return out

    def configure(self, specs: dict[int, dict], align: int = OB_ALIGN_DISABLE):
        """specs: sensor -> {width,height,fps,format} (0/None = any)."""
        s = self.sdk
        self.config = self._call(s.ob_create_config)
        for sensor, spec in specs.items():
            pl = self.profile_lists.get(sensor)
            if not pl:
                continue
            w = int(spec.get("width") or 0)
            h = int(spec.get("height") or 0)
            fps = int(spec.get("fps") or 0)
            fmt_name = str(spec.get("format") or "ANY").upper()
            fmt = FORMAT_IDS.get(fmt_name, -1)
            p = None
            if fmt >= 0:
                try:
                    p = self._call(
                        s.ob_stream_profile_list_get_video_stream_profile,
                        pl,
                        w,
                        h,
                        fmt,
                        fps,
                    )
                except ObError:
                    p = None
            if not p:
                p = self._call(s.ob_stream_profile_list_get_profile, pl, OB_PROFILE_DEFAULT)
            if not p:
                continue
            fmt_actual = self._call(s.ob_stream_profile_format, p)
            self.profile_info[sensor] = {
                "width": self._call(s.ob_video_stream_profile_width, p),
                "height": self._call(s.ob_video_stream_profile_height, p),
                "fps": self._call(s.ob_video_stream_profile_fps, p),
                "format": OB_FORMAT_NAMES.get(fmt_actual, str(fmt_actual)),
            }
            self._call(s.ob_config_enable_stream, self.config, p)
            self.profiles[sensor] = p

        if align:
            self._call(s.ob_config_set_align_mode, self.config, align)

    def start(self):
        s = self.sdk
        self._call(s.ob_pipeline_start_with_config, self.pipeline, self.config)
        self.running = True
        try:
            err = s._new_error()
            s.ob_pipeline_enable_frame_sync(self.pipeline, byref(err))
            if err:
                s.ob_delete_error(err)
        except ObError:
            pass

    def camera_param(self) -> dict:
        p = self._call(self.sdk.ob_pipeline_get_camera_param, self.pipeline)

        def intr(i):
            return {"fx": i.fx, "fy": i.fy, "cx": i.cx, "cy": i.cy,
                    "width": i.width, "height": i.height}

        def dist(d):
            return {n: getattr(d, n) for n in ("k1", "k2", "k3", "k4", "k5", "k6", "p1", "p2")}

        return {
            "depth_intrinsic": intr(p.depthIntrinsic),
            "color_intrinsic": intr(p.rgbIntrinsic),
            "depth_distortion": dist(p.depthDistortion),
            "color_distortion": dist(p.rgbDistortion),
            "depth_to_color": {
                "rot": list(p.transform.rot),
                "trans": list(p.transform.trans),
            },
            "is_mirrored": bool(p.isMirrored),
        }

    def set_int_property(self, prop: int, value: int):
        self._call(self.sdk.ob_device_set_int_property, self.dev, prop, value)

    def get_int_property(self, prop: int) -> int:
        return self._call(self.sdk.ob_device_get_int_property, self.dev, prop)

    def set_bool_property(self, prop: int, value: bool):
        self._call(self.sdk.ob_device_set_bool_property, self.dev, prop, bool(value))

    def get_bool_property(self, prop: int) -> bool:
        return bool(self._call(self.sdk.ob_device_get_bool_property, self.dev, prop))

    def int_property_range(self, prop: int) -> dict:
        r = self._call(self.sdk.ob_device_get_int_property_range, self.dev, prop)
        return {"cur": r.cur, "min": r.min, "max": r.max, "step": r.step, "default": r.default}

    def _copy_frame(self, frame) -> dict:
        s = self.sdk
        fmt = self._call(s.ob_frame_format, frame)
        size = self._call(s.ob_frame_data_size, frame)
        ptr = self._call(s.ob_frame_data, frame)
        if not ptr or not size:
            raise ObError("empty frame")
        raw = ctypes.string_at(ptr, size)
        w = self._call(s.ob_video_frame_width, frame)
        h = self._call(s.ob_video_frame_height, frame)
        ts = self._call(s.ob_frame_time_stamp, frame)
        sys_ts = self._call(s.ob_frame_system_time_stamp, frame)
        idx = self._call(s.ob_frame_index, frame)
        return {
            "format": OB_FORMAT_NAMES.get(fmt, str(fmt)),
            "format_id": fmt,
            "width": w,
            "height": h,
            "timestamp": ts,
            "system_timestamp": sys_ts,
            "index": idx,
            "data": raw,
            "value_scale": 1.0,
        }

    def read(self, timeout_ms: int = 1000) -> dict | None:
        s = self.sdk
        fs = self._call(s.ob_pipeline_wait_for_frameset, self.pipeline, timeout_ms)
        if not fs:
            return None
        try:
            out = {}
            for sensor, getter in (
                (OB_SENSOR_DEPTH, s.ob_frameset_depth_frame),
                (OB_SENSOR_IR, s.ob_frameset_ir_frame),
                (OB_SENSOR_COLOR, s.ob_frameset_color_frame),
            ):
                f = self._call(getter, fs)
                if not f:
                    continue
                try:
                    d = self._copy_frame(f)
                    if sensor == OB_SENSOR_DEPTH:
                        d["value_scale"] = self._call(
                            s.ob_depth_frame_get_value_scale, f
                        )
                    out[SENSOR_NAMES[sensor]] = d
                finally:
                    self._call(s.ob_delete_frame, f)
            return out
        finally:
            self._call(s.ob_delete_frame, fs)

    def stop(self):
        if self.running:
            self._call(self.sdk.ob_pipeline_stop, self.pipeline)
            self.running = False

    def close(self):
        s = self.sdk
        try:
            if self.running:
                self.stop()
        finally:
            if self.config:
                self._call(s.ob_delete_config, self.config)
                self.config = None
            for p in self.profiles.values():
                self._call(s.ob_delete_stream_profile, p)
            self.profiles.clear()
            for pl in self.profile_lists.values():
                self._call(s.ob_delete_stream_profile_list, pl)
            self.profile_lists.clear()
            if self.pipeline:
                self._call(s.ob_delete_pipeline, self.pipeline)
                self.pipeline = None
            if self.dev:
                self._call(s.ob_delete_device, self.dev)
                self.dev = None
            if self.dev_list:
                self._call(s.ob_delete_device_list, self.dev_list)
                self.dev_list = None
            if self.ctx:
                self._call(s.ob_delete_context, self.ctx)
                self.ctx = None


# ---------------------------------------------------------------------------
# decoding helpers
# ---------------------------------------------------------------------------
def yuyv_to_bgr(raw: bytes, w: int, h: int) -> np.ndarray:
    a = np.frombuffer(raw, dtype=np.uint8)
    a = a[: w * h * 2].reshape(h, w, 2)
    y = a[:, :, 0].astype(np.float32)
    u = a[:, 0::2, 1].repeat(2, axis=1).astype(np.float32) - 128.0
    v = a[:, 1::2, 1].repeat(2, axis=1).astype(np.float32) - 128.0
    r = y + 1.402 * v
    g = y - 0.344136 * u - 0.714136 * v
    b = y + 1.772 * u
    return np.clip(np.stack([b, g, r], axis=-1), 0, 255).astype(np.uint8)


def decode_color(raw: bytes, fmt: str, w: int, h: int) -> np.ndarray:
    """Return BGR (OpenCV order)."""
    if fmt == "MJPG":
        try:
            import cv2

            img = cv2.imdecode(np.frombuffer(raw, np.uint8), cv2.IMREAD_COLOR)
            if img is None:
                raise ValueError("cv2.imdecode returned None")
            return img
        except ImportError:
            from io import BytesIO

            from PIL import Image

            img = np.asarray(Image.open(BytesIO(raw)).convert("RGB"))[:, :, ::-1]
            return np.ascontiguousarray(img)
    if fmt in ("YUYV", "YUY2"):
        return yuyv_to_bgr(raw, w, h)
    if fmt == "RGB":
        return np.frombuffer(raw, np.uint8).reshape(h, w, 3)[:, :, ::-1].copy()
    if fmt == "BGR":
        return np.frombuffer(raw, np.uint8).reshape(h, w, 3).copy()
    raise ValueError(f"unsupported color format {fmt}")


def decode_color_rgb(raw: bytes, fmt: str, w: int, h: int) -> np.ndarray:
    """Return RGB (engine order)."""
    if fmt == "RGB":
        return np.frombuffer(raw, np.uint8).reshape(h, w, 3).copy()
    if fmt == "BGR":
        return np.frombuffer(raw, np.uint8).reshape(h, w, 3)[:, :, ::-1].copy()
    if fmt in ("YUYV", "YUY2"):
        return np.ascontiguousarray(yuyv_to_bgr(raw, w, h)[:, :, ::-1])
    if fmt == "MJPG":
        return np.ascontiguousarray(decode_color(raw, fmt, w, h)[:, :, ::-1])
    raise ValueError(f"unsupported color format {fmt}")


def depth_to_mm(raw: bytes, w: int, h: int, scale: float = 1.0) -> np.ndarray:
    a = np.frombuffer(raw, dtype=np.uint16).reshape(h, w).astype(np.float32)
    return a * float(scale)
