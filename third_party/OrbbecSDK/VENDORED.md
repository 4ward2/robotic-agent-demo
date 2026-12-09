# Vendored: Orbbec SDK v1.10.37 public headers

Only the public C/C++ headers (`include/libobsensor`), the upstream
`LICENSE.txt` and `README.md` of Orbbec SDK **v1.10.37** are vendored here, as
the reference for the ctypes binding in `robot_agent/camera/orbbec_api.py`.

- The headers and wrapper code are MIT-licensed
  ("Copyright (c) 2023 OrbbecDeveloper"); see `LICENSE.txt`.
- The SDK **binary** (`OrbbecSDK.dll` / `libOrbbecSDK.so`) is covered by
  Orbbec's separate proprietary license in the same `LICENSE.txt` (use with
  Orbbec products only). It is intentionally **not** included. Install it from
  Orbbec and set `ORBBEC_SDK_DIR`; see `docs/orbbec-setup.md`.
- Upstream: https://github.com/orbbec/OrbbecSDK (v1 branch / v1.10.x releases).
