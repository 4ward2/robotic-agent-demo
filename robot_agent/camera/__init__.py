"""Depth camera layer.

- ``protocol``         NRC1 wire format shared by every camera server and client
- ``orbbec_api``       ctypes binding to the public C API of Orbbec SDK v1.x
- ``capture_service``  real camera (Orbbec DaBai DC1) -> TCP server / recorder
- ``replay_service``   same protocol from a recording or a synthetic scene (no hardware)
- ``client``           ``grab()`` / ``CameraStream`` helpers for consumers
- ``preview``, ``probe``, ``client_example``  developer tools
"""
