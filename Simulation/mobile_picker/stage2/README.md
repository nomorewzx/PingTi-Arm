# Stage 2: uneven-ground, two-RGB, multi-tree prototype

This separate scene preserves the verified stage-1 harvest and all recordings.
It uses the same Fusion-derived robot geometry and gripper appearance. **Only
the existing top and wrist robot cameras are used.** The recording's external
overview camera is an evaluation view, never a navigation observation.

## What is implemented

- A six-DOF free chassis, four driven wheel hinges and cylinder tire contacts
  against a heightfield. Chassis z/roll/pitch are solved by dynamics; base x/y/yaw
  are no longer velocity-actuated planar joints. No free-body pose correction or
  base gravity compensation is applied.
- Four orchard trees, 84 closely spaced fruit of mixed ripeness and 264 opaque
  leaves. Leaves occlude RGB; they do not yet bend or collide. Fruit and foliage
  are static scene content for future perception/IL work. Wood has collision.
- Printed tree labels are an explicit first navigation aid. ArUco detection
  and known-size PnP use RGB only; they do not use simulator depth or segmentation.
  Camera-to-base transforms use the isolated robot FK and joint readings, not
  the full-scene base pose. This is marker-assisted visual servoing, not natural
  tree recognition, mapless general navigation, or an implemented SLAM system.
- A bounded `navigate_to_tree` skill, `scan`, `inspect_tree`, `stop`, and `finish`.
  Target loss stops forward travel; skill timeout returns failure. Two seconds
  of inspection means observing a canopy, not picking fruit.
- An external-agent file protocol. The current conversation's LLM issues skills
  from actual RGB requests. The simulator pauses at idle decision boundaries;
  this is not a deployed continuous LLM service or an inference-latency test.
- `ILPickingPort` raises `NotImplementedError`. No IL training or picking action
  is implemented in this stage.

## Model assumptions

The tire collision radius is 75 mm, following the STEP extents. The rigid frame
has no invented suspension. Wheel friction, 5 Nm torque caps, inertias and masses
remain **estimated simulation parameters**, not vendor performance data. Wheel
PI gains are software control parameters. Joint feedback models motor encoders;
real chassis USB feedback/encoder availability remains to be checked.

MuJoCo can represent terrain contact, pitch/roll, wheel unloading and slip, but
this model does not establish true traction or tipping limits. Mud, soil sinkage,
rubber deformation and vegetation compliance are not modeled. Visual-navigation
motion is deliberately slow (0.10 m/s, yaw 0.35 rad/s command caps). Camera-only
blind zones and reliable near-ground obstacle avoidance remain open work.

## Run and agent interface

From the repository root:

```sh
PYTHONPATH=Simulation/mobile_picker Simulation/mobile_picker/.venv/bin/python Simulation/mobile_picker/stage2/build_scene.py
PYTHONPATH=Simulation/mobile_picker Simulation/mobile_picker/.venv/bin/python -u Simulation/mobile_picker/stage2/run_navigation.py --name new_trial
PYTHONPATH=Simulation/mobile_picker Simulation/mobile_picker/.venv/bin/python Simulation/mobile_picker/stage2/test_navigation.py
```

Rendering on macOS needs the logged-in graphics service. At each decision
boundary the runner writes `request.json`, `request_N.json` and **only two robot
RGB files**. The external agent responds with `command_N.json`, for example:

```json
{"skill":"navigate_to_tree","tree_id":1,"reason":"Clearly observed next tree"}
```

Navigation requires that tree ID to be currently observed. Relative poses in
the request come from image PnP. No ground-truth tree/base/fruit pose is supplied.
`agent_events.json` records actual agent commands and skill results. Replaying
these commands is a replay, not a new LLM run. `evaluation_only.json` and
`evaluation_scene_only.json` contain private construction/physics evaluation
data and are not passed to the navigation policy.

The first trial `outputs/rgb_tree_hop/` stopped after a yaw-control timeout.
Its purely proportional wheel velocity actuator could spin tires without enough
body turning. The retry uses wheel-speed PI at the physics rate with the same
torque cap, mass and friction. The heightfield encoding was also corrected to
preserve its intended height range through MuJoCo's input normalization.

The PI retry `outputs/rgb_tree_hop_v2/` reached tree 1 but timed out en route to
tree 2. The final skill aligns before translating, with hysteresis so a large
bearing error returns it to stationary turning. Neither retry increased the
estimated tire friction, chassis mass or motor torque cap to force a success.

## Recorded result, 2026-11-19

`outputs/rgb_tree_hop_v3/` completed start → tree 1 → tree 2, with two stationary
inspection holds and no IL action. `summary.json`, `agent_events.json` and
`validation.json` record the outcome; both unsuccessful trials remain available.

- Arrival times: 46.10 s at tree 1; 88.30 s at tree 2.
- All four videos contain 1,831 matching frames at 20 fps, 91.55 seconds:
  `synchronized.mp4` (overview / top / wrist / status) and three single views.
- Terrain height range: −14.90 to +15.01 mm. Measured peak roll 1.94°, peak pitch
  1.72°, and settled chassis vertical range 8.05 mm.
- Independent **post-run** trunk-to-base distances at arrival: 0.798 / 0.824 m.
  The visual controller targets the printed sign, offset from the trunk, and
  has estimated pose error. These truth distances did not enter control.
- Nine navigation tests pass, including an actual contact-driven free-body
  turning test. The video validator also checks frame counts and that each
  selected tree was visually observed when its skill was dispatched.

`terrain_response.png` / `.pdf` display offline route, attitude, height and
contact counts. Contact counts fluctuate from one to four; this rigid tire,
no-suspension contact model requires physical calibration before interpreting
wheel unloading quantitatively. No real traction/tipping claim follows.

The canopy is dense but can be clipped at the upper edge of the wrist view in
the fixed navigation posture. A separate active inspection posture is still
needed before integrating perception and picking. `inspect_tree` currently
holds and records; it does not solve that viewpoint problem.

See `agentic_navigation_research.md` for the primary-source research and
`architecture.mmd` for the recommended architecture. The current execution is
the native MuJoCo RGB skill, not a deployment of LM-Nav, NaVILA, ViNT or Nav2.

## Next engineering steps

1. Evaluate more terrain seeds, tree layouts and blocked routes; record contacts,
   tracking error, slips, collisions, failure recovery and false arrival rates.
2. Replace marker dependence with camera-only localization and semantic tree
   mapping. Confirm actual camera intrinsics and overlapping ground view first.
3. Move the wrist view from the navigation pose to a canopy inspection pose;
   the close-range upper canopy can lie at the current wrist image boundary.
4. Add fruit instance tracking, occlusion confidence and reachable inspection
   viewpoints. Visible red connected regions are not a true fruit count.
5. Connect a deployed LLM tool caller and ROS navigation backend, then benchmark
   latency, cancellation and stale-observation stops. Nav2 is not installed or
   being claimed as the backend of this native MuJoCo prototype.
6. Later connect the IL policy port. Preserve base/arm mutual exclusion: brake
   before picking, keep the lift low for travel, and limit lift velocity.
