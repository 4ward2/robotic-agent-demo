---
name: smolvla
description: Load when you plan to connect the SmolVLA vision-language-action policy through LeRobot; the interface is declared but not wired in.
---

# SmolVLA policy (interface only)

A small vision-language-action (VLA) policy: it takes an image plus a language
instruction and outputs arm actions. It is to be connected via **LeRobot**;
this repository does not run it yet.

## What it does (once connected)

- Input: camera image(s) + a short instruction (e.g. "pick up the red mug").
- Output: a sequence of arm + gripper actions.

## Inputs / outputs

- Input (planned): image + instruction text, as defined by the LeRobot VLA
  contract.
- Output (planned): action vector for the arm + gripper.

## How to run in this repo

No entrypoint yet. The connection point is LeRobot
(`pip install lerobot`), wrapping the policy behind the action interface the
broker jobs use. Route every action through the broker's safety clamps.

## Limits

- **Interface-only**: `entrypoint` is null; nothing imports it today.
- Language grounding is only as good as the demonstrations it was trained on.
- Never bypass the broker safety clamps when executing policy output.
- License: see upstream before use.
