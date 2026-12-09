# Block programs

A block program is a small, finite JSON program that an LLM can write once.
The executor runs it on the host that reaches the arm broker, verifying every
step. Format: `{"version": 1, "blocks": [...]}`. Direction words can be
Chinese or English.

| Block | Example | Meaning |
|---|---|---|
| Translate | `{"move": "left", "mm": 2}` | Orientation-preserving move in the fixed base frame: forward/back ±X, left/right ±Y, up/down ±Z (`前/后/左/右/上/下` also accepted). |
| Turn | `{"turn": "right", "deg": 3}` | Relative J1 rotation. Seen from above the base, left is counter-clockwise. |
| Go to point | `{"goto": "pick"}` | Taught 7-joint pose (see `say "remember pick"`). |
| Approach | `{"approach": {"waypoint": "pre"}, "distance_mm": 3, "tolerance_mm": 0.3, "step_mm": 5, "max_steps": 6}` | Step toward a taught point, re-measuring after each verified step, until the gap is inside the tolerance band. With `{"range": "tof_down"}` it uses a 1-D range sensor instead. |
| If | `{"if": {"recognized": "part_a", "min_confidence": 0.9}, "then": [...], "else": []}` | Reads one observation and runs the selected branch. |
| Until | `{"until": {"near_object": "part_a", "mm": 20}, "do": [{"move": "forward", "mm": 2}], "max_steps": 4}` | Checks the condition first, then runs the body. If the condition still fails after `max_steps` rounds, the program stops. |

Conditions:

- `{"near_waypoint": "pick", "mm": 5}` is the 3-D distance between the
  measured link7 position and the taught pose's link7 position. The
  orientation may differ, so use `goto` to restore the posture.
- `{"recognized": "part_a", "min_confidence": 0.9}` is true when the target is
  seen with enough confidence. An explicit `seen: false` makes it false. A
  missing record is *unknown* and stops the program.
- `{"near_object": "part_a", "mm": 20}` uses the perception process's
  calibrated tool-to-target distance. It stops if the target is not visible.

## Validation before motion

The whole program is validated before the first motion, including branches
that will not be taken. Programs may nest at most 8 levels, visit at most 128
blocks on any execution path, and every `max_steps` must be in 1..64. Unknown
fields, non-numeric or non-finite values, booleans used as numbers and unknown
directions are all rejected. A refused or out-of-tolerance step, or missing or
stale observations, stop the whole program with an error.

```bash
python -m robot_agent.agent.cli blocks examples/blocks/square.json                     # validate
python -m robot_agent.agent.cli blocks examples/blocks/blind-distance.json \
    --simulate examples/blocks/blind-distance-scene.json                               # offline
python -m robot_agent.agent.cli blocks examples/blocks/square.json --execute            # broker
```

## Approach (blind distance control)

Each step moves `min(step_mm, remaining gap)` along the measured offset.
`approach` stops with an error if the gap becomes negative (too close), if the
distance does not shrink, if the feedback becomes invalid, or if `max_steps`
runs out. It re-measures right before dispatch and cancels the step if the
distance or direction changed by more than the tolerance. Starting inside the
tolerance band moves nothing.

`examples/blocks/blind-distance.json` with its scene approaches a taught
point to 3 mm, then a virtual surface to 12 mm, and returns to the start. In
the offline scene, the point distance converges from 21.43 mm to 3 mm in 4
steps and the surface distance from 34.99 mm to 12 mm in 5 steps. These are
kinematic results only: there is no contact, brake, compliance or dynamics
model.

## Observation file

Perception runs as a separate local process. Each cycle it atomically replaces
one UTF-8 JSON file, which is passed with `--observations`. `observed_at` is
the Unix time of the actual sample. A sample must be ≤ 1 s old and newer than
the last completed motion; the executor waits up to 1 s for a fresh one.

```json
{
  "observed_at": 1760000000.25,
  "targets": {
    "part_a": {"seen": true, "confidence": 0.96, "tool_distance_mm": 18.2},
    "part_b": {"seen": false}
  },
  "ranges": {
    "tof_down": {"valid": true, "distance_mm": 34.99, "toward_base": [0, 0, -1]}
  }
}
```

`toward_base` is the unit vector, in the base frame, from the tool reference
point toward the surface. Tool offsets, mounting and valid range are the
sensor plugin's job. A missing or stale reading is never replaced by an
estimate.

## Simulation scenes

`--simulate` (or `arm_run_blocks(mode="simulate")`) loads a scene with the
start joints, named joint-space waypoints and virtual range planes. It reuses
the real FK/IK, and is mutually exclusive with `--execute`.

```json
{"start_deg": [50, 30, 32, 59, 0, 0, 0],
 "waypoints_deg": {"pre_grasp": [53, 30, 32, 59, 0, 0, 0]},
 "planes": {"tof_down": {"toward": "down", "coordinate_mm": 400}}}
```

## Examples

| File | What it shows |
|---|---|
| `examples/blocks/square.json` (+ `square-scene.json`) | 20 mm square in the base XY plane plus a ±5° turn; returns to start |
| `examples/blocks/turn-and-return.json` | `if` / `until` on `near_waypoint` with a closed-loop correction (Chinese names) |
| `examples/blocks/blind-distance.json` (+ scene) | waypoint and range `approach`, then `goto` |
| `examples/blocks/pick-if-seen.json` | perception conditions (needs an observation file) |
