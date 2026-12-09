"""Arm backends, models and safety clamps.

Submodules are imported lazily on purpose: ``nero_can`` and ``piper_can``
need the vendor SDK (``pyAgxArm``) only when a real backend is connected, and
``sim`` must work on a laptop with nothing but the standard library.

- ``base``       ``ArmModel``, ``NERO`` / ``PIPER`` constants, ``ArmBackend`` protocol
- ``sim``        ``SimArm``: deterministic first-order joint simulator
- ``nero_can``   ``NeroArm`` / ``MockNeroArm`` (AgileX NERO 7-DoF over CAN)
- ``piper_can``  ``PiperArm`` (AgileX Piper 6-DoF over CAN)
- ``safety``     ``Integrator6`` ramp/soft-limit integrator, ``step_guard``, lead cap
- ``kinematics`` NERO forward kinematics
"""
