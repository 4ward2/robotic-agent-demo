# Object tracker + visual servo (`apps/object_track/can_track.py`)

> Try it without hardware: start the synthetic camera
> (`python -m robot_agent.camera.replay_service`, it shows a moving green box)
> and the simulated arm (`python -m robot_agent.broker.armd --backend sim`), then
> run `python apps/object_track/can_track.py preview` or
> `python apps/object_track/can_track.py follow --observe`.

Wrist-camera tracker + visual servo for the green can. It never opens CAN: all
motion goes through the arm broker (`RA_BROKER_HOST:RA_BROKER_PORT`, default `127.0.0.1:7789`), so the
gamepad keeps priority and can take over at any time.

## Preview / aim

```powershell
python apps\object_track\can_track.py preview
python apps\object_track\can_track.py aim --execute
```

- `preview` shows the CSRT box, target crosshair and pixel error.
- `aim` probes J6 (yaw) and J4 (pitch), estimates the local image Jacobian, and
  moves the can onto the crosshair. `--execute` is required to move.

## Follow (continuous visual servo)

```powershell
# safest first run: track and log, send no motion
python apps\object_track\can_track.py follow --observe

# stream targets continuously (default)
python apps\object_track\can_track.py follow

# old stop-and-go behaviour
python apps\object_track\can_track.py follow --wait
```

The follow loop is **PID by default**: the measured pixel error feeds a
2-axis PID (`kp=0.6, ki=0.15, kd=0.05`) and the integral removes the steady
offset a pure P loop leaves. Targets are sent without waiting for each move to
settle; the teleop still applies its 60 deg step guard, 8 deg lead cap, soft
limits, ramp and fault checks.

The old sliding-window lead is opt-in (`--predict`) and much smaller now:
`window=0.20 s`, `lead=0.08 s`, `max=40 px`, `min_samples=2`. PID mode uses
the measured centre and no lead, so the aim point does not run far ahead.

At an extended pose the real J4 pitch response can be **much weaker** than the
static `-15 px/deg` guess, which makes up/down alignment feel dead. Add
`--calibrate`: the follow probes J6 and J4 by `--calibrate-deg`, measures the
actual 2x2 image Jacobian, restores the pose, and uses that matrix for the PID.
This is the recommended mode when vertical alignment matters.

### J2 pitch assist

J4 has only 59 deg of travel below the horizontal home and 122 deg above it, so
downward motion can exhaust J4 before the object leaves the frame. Follow now
reserves `--j4-soft-margin` (default 8 deg) before each J4 hard limit. When the
J4 command would cross that soft limit, follow adds J2 as the coarse pitch
backup and moves J4 in the opposite direction:

```
J4 low soft limit  -> J2 down + J4 up   (extend downward)
J4 high soft limit -> J2 up   + J4 down (extend upward, the requested coupling)
```

The pair supplies the image motion J4 can no longer reach. Measured locally:
J2 `dv/dJ2 = -32.3 px/deg`, J4 `dv/dJ4 = -18.1 px/deg`. With the default
`--j2-j4-ratio 1.0`, the pair gives about `14.2 px/deg` of J2 motion.

- enabled by default; disable with `--no-j2-pitch-assist`;
- J2 is clamped 2 deg inside its soft limits; J4 stays inside its soft limits;
- `--j2-assist-max-step 2.0` limits J2 per follow tick;
- the log prints `J2 assist: ...` and the servo line includes the J2 move.

| Option | Default | Meaning |
|---|---|---|
| `--observe` | off | track/log only; no motion, no broker required |
| `--wait` | off | wait for each move to settle (old mode) |
| `--pid` / `--no-pid` | on | image-space PID closed loop |
| `--pid-kp` | 0.6 | proportional gain |
| `--pid-ki` | 0.15 | integral gain |
| `--pid-kd` | 0.05 | derivative gain |
| `--pid-integral-max` | 200 | integral clamp (px*s) |
| `--pid-deriv-filter` | 0.70 | derivative low-pass |
| `--pid-out-max` | 250 px | PID output clamp |
| `--calibrate` | off | probe J6/J4 and measure the real Jacobian before follow |
| `--calibrate-deg` | 2 deg | probe angle |
| `--predict` / `--no-predict` | off | non-PID lead predictor |
| `--predict-window` | 0.20 s | velocity averaging window |
| `--predict-lead` | 0.08 s | look-ahead time |
| `--predict-min-samples` | 2 | minimum samples before predicting |
| `--predict-max-px` | 40 px | clamp on the predicted offset |
| `--predict-max-speed` | 600 px/s | reject a tracker jump above this speed |
| `--deadband` | 6 px | no move inside this pixel error |
| `--gain` | 0.6 | P gain for `--no-pid` |
| `--max-step` | 6 deg | max joint step per loop |
| `--min-step` | 0.12 deg | ignore smaller corrections |
| `--lead-deg` | 8 deg | max target lead over measured q (matches teleop) |
| `--j2-pitch-assist` / `--no-j2-pitch-assist` | on | J2 coarse pitch when J4 saturates |
| `--j2-response` | 32.3 px/deg | measured dv/dJ2 for the assist |
| `--j2-j4-ratio` | 1.0 | J4 reverse-compensation degrees per J2 degree |
| `--j2-assist-max-step` | 2.0 deg | max J2 step per follow tick |
| `--j4-soft-margin` | 8 deg | reserve before the J4 hard limit for the assist |
| `--loop-s` | 0.08 s | pause after each streamed target |
| `--settle-s` | 0.8 s | wait-mode settle time |
| `--log-s` | 1.0 s | status/move log interval |

Tuning tips:

- If the arm overshoots a slow/stationary can, reduce `--gain` or
  `--predict-lead`.
- If it lags a fast can, increase `--predict-lead` slightly (0.25–0.35 s) and
  check `v=(...)px/s` in the log.
- If the log shows `v` spikes or the prediction is rejected, check the tracker
  box; `--no-predict` falls back to the measured centre.
- `--observe` is the recommended way to verify the tracker and prediction
  before enabling motion.

## J1 contact exploration (burst mode)

J1 has real obstacles on both sides (for example the vise). `explore` probes
them in small low-speed bursts and stops on the first stall instead of pushing
into them:

```powershell
# forward (+)
python apps\object_track\can_track.py explore --execute `
  --explore-step 1.5 --explore-speed 4 --explore-contact-s 0.45

# reverse (-): requires the explicit operator override
python apps\object_track\can_track.py explore --execute --explore-direction -1 `
  --allow-j1-reverse --explore-step 2 --explore-speed 5 `
  --explore-contact-s 0.4 --explore-max-deg 90
```

- forward runs without an override; reverse refuses unless
  `--allow-j1-reverse` is passed;
- every burst re-anchors on the measured pose, so the joint starts from rest;
- after a 0.3 s ramp grace, if J1 does not move for `--explore-contact-s`, the
  tool holds and stops immediately; it does not wait for the controller's
  collision latch and does not push further;
- the forward contact is saved to `$RA_DATA_DIR/object_track/nero-j1-forward-max.json` as
  `contact_deg` plus a `j1_forward_max_deg` cap 1.5 deg below it;
- the reverse contact is saved to `$RA_DATA_DIR/object_track/nero-j1-reverse-min.json` as
  `contact_deg` plus a `j1_reverse_min_deg` cap 1.5 deg above it;
- `guide`, the lost-object ratchet and auto-home enforce the forward cap and
  remain forward-only; reverse movement is only the explicit `explore`
  override;
- delete the corresponding file to clear a learned cap after moving the vise.

Real runs:

- forward contact **J1 65.77 deg**, held at 65.70 deg;
- reverse contact **J1 -69.32 deg**, held at -69.18 deg;
- both runs ended with all seven joints enabled, `arm_status=NORMAL`, no
  faults and no collision latch. Usable base range is about
  **-69.3 to +65.8 deg**.

## Guide mode (J1 forward-only ratchet)

`guide` moves the arm away from J2/J6 limits without ever reversing J1:

```powershell
python apps\object_track\can_track.py guide --execute --guide-cycles 3
```

Per cycle:

1. J6 lead by `--yaw-step`; J1 increases by `--yaw-comp` (only outward);
   J6 reverses by `--yaw-back`.
2. J7 leads by `--pitch-step`; J2 compensates by `--pitch-j2-comp`; J4
   **always moves opposite to J2** by `--pitch-j4-comp` (J2 up -> J4 down,
   J2 down -> J4 up); J7 reverses by `--pitch-back`.

Strict guards:

- any J1 target above the learned contact cap is clamped and logged as
  `guide_j1_forward_cap`;
- any J1 target below measured J1 is clamped and logged as
  `guide_j1_forward_only`;
- J2/J4 must be enabled before every phase; if either is disabled the guide
  aborts (they are never disabled by this tool);
- only small low-speed phases (`--guide-speed`, default 5%).

## Lost-object re-search

When the CSRT tracker drops the can, `follow` does not give up immediately:

1. **Motion chain**: every usable frame appends the target centre to a 0.6 s
   history (`MotionChain`). A large reseed jump clears the chain, so only real
   object motion contributes. At the moment of loss the least-squares velocity
   `(vx, vy)` is frozen for the search.
2. **Motion-ray image search** (default 0.6 s): predict the centre along
   `last_center + v * dt` (dt capped at 1 s), sample along that ray, and accept
   only a box that still passes the target checks. Fall back to the clockwise
   poll, whole-frame blob search and template match. No joints move.
3. **Directional look**: short J6 (yaw) / J4 (pitch) steps in this order:
   motion direction first, then **right, down, left, up**. A blind loss with no
   velocity starts **right, down, left, up** — it can no longer only search
   left/up. Each direction is two 5 deg steps with a frame check before and
   after, then the arm recenters before the next direction.
4. **J1-forward guide ratchet**: J1 is only ever commanded outward (never
   reversed). Each cycle yaw and pitch **alternate** (right/left, up/down):
   - J6 lead by `--sweep-yaw-step`; J1 increases by `--sweep-yaw-comp`;
     J6 reverses by `--sweep-yaw-back`;
   - J7 leads by `--sweep-pitch-step`; J2 compensates by
     `--sweep-pitch-j2-comp`; J4 reverse-compensates by
     `--sweep-pitch-j4-comp`; J7 reverses by `--sweep-pitch-back`.
   The camera is checked before and after every phase; the sweep stops on the
   first detection. If J1 reaches the learned contact cap (or its soft limit)
   or `--sweep-max-cycles`, the scan ends and the home timer starts. A guide
   request above the cap is clamped as `guide_j1_forward_cap`; one that would
   lower J1 is clamped as `guide_j1_forward_only`.
5. If nothing is found after 10 s, move to the horizontal home pose and hold
   (see below). Auto-home is a **posture move only**: J1 is held at its
   measured angle and is never reversed. With `--no-home-on-lost`, the old
   `--lost-grace-s` hold/stop applies instead.

| Option | Default | Meaning |
|---|---|---|
| `--lost-search` / `--no-lost-search` | on | enable lost re-search |
| `--image-search-s` | 0.6 s | image search before the physical sweep |
| `--motion-scan` / `--no-motion-scan` | on | motion/directional look before the guide ratchet |
| `--motion-min-speed` | 25 px/s | minimum last speed for a motion-first order |
| `--motion-scan-steps` | 2 | steps per direction |
| `--motion-scan-deg` | 5 deg | degrees per look step |
| `--motion-scan-speed` | 10 % | look move speed |
| `--motion-scan-timeout` | 8 s | per-step look timeout |
| `--redetect-score` | 0.55 | template-match acceptance score |
| `--template-update-s` | 0.5 s | refresh the template while tracking |
| `--sweep-joint` | 1 | guide scan uses J1 only |
| `--sweep-yaw-step` | 20 deg | J6 lead per guide cycle |
| `--sweep-yaw-comp` | 15 deg | J1 outward compensation |
| `--sweep-yaw-back` | 10 deg | J6 reverse per cycle |
| `--sweep-pitch-step` | 10 deg | J7 lead per cycle |
| `--sweep-pitch-j2-comp` | 8 deg | J2 primary pitch compensation |
| `--sweep-pitch-j4-comp` | 3 deg | J4 small reverse compensation |
| `--sweep-pitch-back` | 5 deg | J7 reverse per cycle |
| `--sweep-guide-speed` | 20 % | guide scan speed |
| `--sweep-guide-timeout` | 10 s | per-phase timeout |
| `--sweep-max-cycles` | 30 | cap; J1 outward limit also stops |
| `--sweep-yaw-dir` | 0 | 0=alternate right/left; ±1 start side |
| `--sweep-pitch-dir` | 1 | 1=start up, -1=start down; alternates |
| `--sweep-full` | on | legacy; guide scan runs to limit when on |
| `--sweep-sign` / `--sweep-step` / `--sweep-speed` | legacy | old continuous J1 sweep options |

**Safety:** the physical sweep rotates the whole arm at its current reach.
Clear the workspace first. Use `--observe` or `--no-lost-search` to test the
tracking without any sweep. The sweep uses the teleop's new `fast` goto flag;
restart the teleop once after updating it, otherwise the sweep still works but
uses the old 0.35x goto speed.

## Green-box drift guard

CSRT can drift onto a background corner (usually the upper-left) when the can
is occluded or leaves the frame. The follow loop now rejects that:

- every frame: the CSRT box must contain at least `--green-min-ratio` (default
  8%) green pixels **and** its largest green component must score at least
  `--green-min-score` (default 0.55) on the tall/filled/size can-likeness
  score; otherwise the box is discarded and re-seeded from the nearest
  can-like green blob. A wide green safety-exit sign is rejected here even
  though it is green;
- every `--green-check-every` frames (default 5): the box must overlap the
  green blob with IoU >= `--green-iou-min` (default 0.15); otherwise re-seed;
- template re-detection is also rejected unless the matched crop has green;
- a re-seed resets the sliding-window predictor and the tracker, so the arm
  never chases the ghost box to a limit.

| Option | Default | Meaning |
|---|---|---|
| `--green-min-ratio` | 0.08 | minimum green fraction inside the CSRT box |
| `--green-min-score` | 0.55 | can-likeness score (tall/filled/size); rejects exit signs |
| `--green-check-every` | 5 | periodic green/IoU check interval; 0=off |
| `--green-iou-min` | 0.15 | re-seed below this box/green IoU |
| `--redetect-score` | 0.55 | template re-detection confidence |

## SAM 2.1 anchor

`--target sam` (or `--sam` with a seeded target) runs SAM 2.1 tiny in a
background thread from `$RA_MODELS_DIR/sam2.1_t.pt` (Ultralytics SAM 2.1; optional, `pip install ultralytics`).  CSRT tracks at camera rate; every
`--sam-every` seconds a SAM mask is produced from the current box and used as
an anchor.  A mask must pass score, fill, area-ratio and aspect-ratio checks;
a thin window frame has low mask fill and is rejected.

```powershell
python apps\object_track\can_track.py follow --target sam --seed-box 498,330,142,150 `
  --sam-device cpu --sam-imgsz 640 --sam-every 2.0
```

- GPU: this laptop currently fails SAM/FastSAM CUDA allocation even with free
  memory, so use `--sam-device cpu`.
- CPU SAM at `imgsz=640` is about 1.5 s per anchor; the CSRT loop is not
  blocked.
- Use `--sam-min-score 0.70` (default); lower it only if the object is
  partially occluded.

## Wrist self-rescue / illegal-angle rebound

J6 and J7 are protected before they reach a soft limit:

- J6 high side: target is pulled to `55 - 6 - 4 = 45°`; low side to
  `-42 + 6 + 4 = -32°`.
- J7 high side: `90 - 5 - 3 = 82°`; low side to `-90 + 5 + 3 = -82°`.
- The rebound runs even when the can is centered, so a wrist held at a limit
  is nudged inward instead of staying stuck. Only `--rebound-joints`
  (default `6,7`) are touched.

This is a target-level rebound, not a driver reset; the teleop's 60° step
guard, ramp, limits and fault checks still apply. If a joint is mechanically
jammed, the rebound cannot fix it — inspect the cable.

The broker `joint_target` now drives J7 through its own controlled goto (the
7th `joints_deg` value). D-pad manual input cancels that goto, so the operator
keeps priority. This is what lets `move_joints` and the lost-home pose center
J7, not just J1–J6.

## 10 s lost -> horizontal home

After `--lost-home-s` (default 10 s) without a target, `follow` stops the
search and moves to the known horizontal pose (`RESTORE_POSE`, reach ≈ 751 mm,
tool nearly horizontal) through intermediates that respect the 60° guard. It
then holds and exits; it does not disable the arm.

| Option | Default | Meaning |
|---|---|---|
| `--home-on-lost` / `--no-home-on-lost` | on | home after the lost timeout |
| `--lost-home-s` | 10 s | time without a target before homing |
| `--home-pose` | empty | 7 comma-separated home angles; empty = horizontal pose |
| `--home-speed` | 10 % | home move speed |
| `--home-timeout` | 25 s | home move timeout |
| `--rebound-joints` | `6,7` | joints protected by the rebound |

If `--no-home-on-lost` is used, the old `--lost-grace-s` hold/stop applies.

## Broker priority

The broker rejects commands while the gamepad/manual input is active. If that
happens the follow loop stops instead of fighting the operator. The arm holds
its last target on exit; it is not disabled.

## Strict safety: J2/J4 and the rest of the arm

- **J1, J2, J3, J4 and J5 must never be disabled.** J2/J4 carry the arm; they
  must keep holding torque at all times.
- The only permitted disable path is wrist-only **J6/J7**, one at a time, via
  `tools/nero_recover.py`, with mechanical support and after verifying J1-J5
  remain enabled.
- `disable_all_ordered()` and global disable are forbidden; the teleop raises.
- Auto-home after a lost target is a **pose move only**; it never disables a
  joint.
- A collision/overcurrent/stall latch (`COLLISION_OCCURRED`, etc.) is not
  auto-reset. Inspect the arm, then recover explicitly.

## Adapting to your rig

- Joint poses (`RESTORE_POSE`, the `VERTICAL_*` grasp family) and the jaw-gap
  pixel (`TARGET_U/TARGET_V`) live in `tools/rig.py`. They were taught on one
  NERO with a wrist-mounted DC1; re-teach them for your mounting before using
  `--execute`.
- Colour thresholds for the `green` / `white` / `silver` targets are at the top
  of `can_track.py`.
- Overlay labels use a CJK font if one is found; set `RA_OVERLAY_FONT` to a
  `.ttf/.ttc` path to pick one.
