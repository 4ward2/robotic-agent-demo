---
name: act
description: Load when you plan to connect the ACT imitation-learning policy through LeRobot; the interface is declared but not wired in.
---

# ACT policy (interface only)

Action Chunking with Transformers (ACT): an imitation-learning policy that
predicts short action chunks from camera observations and joint state. It is
to be connected via **LeRobot**; this repository does not run it yet.

## What it does (once connected)

- Input: camera image(s) + current joint/gripper state.
- Output: a chunk of future joint/gripper actions, executed closed-loop.

## Inputs / outputs

- Input (planned): observation dict as defined by the LeRobot policy contract.
- Output (planned): action vector for the arm + gripper.

## How to run in this repo

No entrypoint yet. The connection point is LeRobot
(`pip install lerobot`, then wrap the policy behind the same action interface
the broker jobs use). Keep the arm's safety clamps in front of any policy
output.

## Limits

- **Interface-only**: `entrypoint` is null; nothing imports it today.
- Needs demonstration data collected for the target arm and camera.
- Never bypass the broker safety clamps when executing policy output.
- License: see upstream before use.
