---
name: diffusion-policy
description: Load when you plan to connect the Diffusion Policy imitation-learning policy through LeRobot; the interface is declared but not wired in.
---

# Diffusion Policy (interface only)

Visuomotor policy learning via action diffusion: a denoising model turns
camera observations into smooth action sequences. It is to be connected via
**LeRobot**; this repository does not run it yet.

## What it does (once connected)

- Input: camera image(s) + robot state.
- Output: a chunk of future actions, denoised from noise at each step.

## Inputs / outputs

- Input (planned): observation dict as defined by the LeRobot policy contract.
- Output (planned): action vector for the arm + gripper.

## How to run in this repo

No entrypoint yet. The connection point is LeRobot
(`pip install lerobot`), wrapping the policy behind the action interface the
broker jobs use. Route every action through the broker's safety clamps.

## Limits

- **Interface-only**: `entrypoint` is null; nothing imports it today.
- Diffusion sampling is slower than a single forward pass; plan the control
  loop accordingly.
- Needs demonstration data collected for the target arm and camera.
- License: see upstream before use.
