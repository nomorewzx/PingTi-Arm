# Mobile orchard picker — stage 1

Latest: [stage 4](stage4/README.md) keeps the camera mast fixed, corrects the
previous initial-pose interference, and verifies stow/navigation/observation
transitions with per-part self-collision envelopes over the recorded joint path.

The separate [stage-2 prototype](stage2/README.md) adds a contact-driven free
chassis, uneven terrain, dense foliage and two-RGB navigation between trees.
The planar-base limitations below describe stage 1; its harvest outputs remain
unchanged.

The [stage-3 prototype](stage3/README.md) removes signs, uses natural RGB stem
features and active wrist framing, and expands the orchard to 3 rows × 4 columns
with approximately 70 mm terrain relief. Its navigation and inspection videos
are separate from the stage-1 harvest.

MuJoCo 3.3.7 demonstration using the assembled mobile picker's **Fusion V9 STEP**.
The arm's original CAD joint axes and limits are reconstructed from
`fusion/mobile_picker/integration/current_state.json`; this does not substitute
the separate v4 URDF for the arm already present in the mobile assembly.

The controller completes: RGB acquisition, mobile approach, lift, pregrasp,
insertion, closure, pull, transfer, release, arm retraction and RGB bin verification.

## Run

From the repository root:

```sh
python3.12 -m venv Simulation/mobile_picker/.venv
Simulation/mobile_picker/.venv/bin/pip install -r Simulation/mobile_picker/requirements.txt
Simulation/mobile_picker/.venv/bin/python Simulation/mobile_picker/build_assets.py
Simulation/mobile_picker/.venv/bin/python Simulation/mobile_picker/build_scene.py --seed 42
Simulation/mobile_picker/.venv/bin/python -u Simulation/mobile_picker/run.py --name harvest_lift_limited
Simulation/mobile_picker/.venv/bin/python Simulation/mobile_picker/validate_recording.py harvest_lift_limited
Simulation/mobile_picker/.venv/bin/python Simulation/mobile_picker/render_gripper_cycle.py
```

On a fresh checkout, build the stage-1 scene before running the stage tests or
generating later stages. The following commands rebuild the later scenes and
collision meshes for the current checkout:

```sh
py=Simulation/mobile_picker/.venv/bin/python
"$py" -m pip install -r Simulation/mobile_picker/stage4/requirements-extra.txt
"$py" Simulation/mobile_picker/stage2/build_scene.py
"$py" Simulation/mobile_picker/stage3/build_scene.py
"$py" Simulation/mobile_picker/stage4/build_collision_model.py
"$py" Simulation/mobile_picker/stage5/build_layout.py
```

The scene builders regenerate the XML, stage-specific meshes and evaluation
fixtures locally. Run recordings, plots and diagnostic captures are local
outputs. The stage-4 pose configuration is versioned and reused by its builder.
The stage-3 and stage-4 tests use a few archived RGB frames and joint samples
from their `testdata/` directories.

`ffmpeg` and `ffprobe` must be on PATH. On macOS the rendering process needs
access to the logged-in user's graphics service. It renders offscreen and does
not need a Fusion window or an interactive MuJoCo viewer. CAD-derived meshes are
already included in `assets/`, so rebuilding those assets is optional.

`--no-video` runs the same RGB perception/control loop and saves phase PNGs and
logs without encoding video. `--blackout 2` feeds black RGB frames for the first
two simulated seconds. `build_scene.py --seed <integer>` samples a new fruit
position within the first-stage reachable region. Rebuild for seed 42 to return
to the delivered scene. Rendering/encoding speed does not change simulation time.

## Observation boundary

- `controller.py` accepts only `Observation(time, joints, top, wrist)`.
- Each camera frame contains RGB pixels, an assumed pinhole FOV, and its camera
  pose calculated from **robot-only forward kinematics and encoder readings**.
- The controller receives no fruit positions/IDs, simulator depth, segmentation,
  attachment state, full-scene MuJoCo model/data, or evaluation files.
- Fruit localization uses red RGB contours. It triangulates calibrated camera
  rays when both cameras see the fruit; otherwise it uses the declared 22 mm
  sphere-radius prior until reliable stereo is available. A temporal filter
  fuses stereo during acquisition/approach/lift; the static fruit map is locked
  before final insertion so partial finger occlusion cannot corrupt its center.
  RGB observations continue to verify fruit following and the final bin result.
- Bin localization uses its blue RGB outline and the declared 0.60 m rim-height
  prior. These appearance/size/height priors are specific to this first stage.
- IK owns `robot_kinematics.xml`, which contains only robot bodies. Its geometry
  has no fruit, tree, bin, or target body.
- `run.py` owns physical simulation, contacts and attachment constraints. That
  environment necessarily accesses physical body state to simulate attachments
  and independently evaluate the outcome; these fields never enter observations.
- `scene_evaluation_only.json` and `evaluation_truth_only.json` are evaluation
  artifacts, never policy inputs. No fruit qpos is teleported during execution.

Tests:

```sh
Simulation/mobile_picker/.venv/bin/python Simulation/mobile_picker/test_perception.py
Simulation/mobile_picker/.venv/bin/python Simulation/mobile_picker/test_gripper.py
Simulation/mobile_picker/.venv/bin/python Simulation/mobile_picker/test_lift.py
```

They verify synthetic two-RGB triangulation, that black images cause no approach,
the robot-only IK model, and the controller/environment import boundary. The
gripper checks additionally cover nominal opening conversion, moving/fixed part
transforms, and the collision patches' fit to the native CAD surfaces.

## Robot, cameras and physical scope

- Visual geometry comes from the V9 retracted STEP: 369 substantial CAD solids,
  grouped by the recorded joints, with small fastener details omitted. Large
  triangle sets are split without decimation for MuJoCo's per-STL face limit.
- Five arm revolute joints and the original moving jaw are retained. The TCP is
  a simulation jaw-gap reference, not a physically calibrated hardware TCP.
- Gripper commands are nominal 0..100% opening, mapped by `gripper.py` to raw
  V9 CAD angles -12..90 degrees. They are not measured finger gap in millimetres.
  Only `moving_gripper` rotates; the fixed finger, servo case and plug camera
  stay on the fixed gripper carrier. Fruit contact can stop closure above 0%.
- The two lift stages each travel 150 mm, providing a 300 mm total platform
  stroke; equal stage travel follows the existing assembly's stated assumption.
- The planar base accepts differential-drive forward/yaw commands, with odometry
  position hold while picking. Wheel rotation is visual; tire slip, uneven ground,
  electrical drives and suspension are not modeled.
- The wrist camera follows the actual plug-in mount. Top follows the 500 mm mast
  on the moving lift platform. Both retain 32 x 32 mm PCB geometry. Lens intrinsics
  are assumptions: 640 x 480 RGB, 100 degree wrist VFOV and 110 degree top VFOV.
  The image orientation is upright; actual sensor orientation/lens needs calibration.
- Detailed CAD is visual. Arm/finger/environment contacts use simple primitives;
  robot self-collision is disabled in this first stage. Joint torque limits are
  simplified; masses/inertias and servo tuning are estimates, not identified data.
- A short-lived two-finger contact condition enables a weld grasp assist while
  preserving the fruit's current pose. It avoids requiring a calibrated compliant
  fingertip model. The stem constraint is released under measured load during a
  backward pull. Opening the jaw releases the assist; the fruit then falls and
  collides with the bin under gravity. These are simplified attachment models,
  not validated fruit-stem fracture or fruit-damage mechanics.
- Foliage, cable flexibility and electrical behavior are not simulated. The
  orchard is a sparse procedural test scene with one ripe, reachable fruit.

## Recorded deliverables

The original recording is in `outputs/first_harvest/`. The first contact geometry
correction is in `outputs/gripper_corrected/`; the prior gradual-command revision
is in `outputs/gripper_gradual_harvest/`; the material revision remains in
`outputs/harvest_fusion_materials/`. The current recording, with limited lift
speed/acceleration and Fusion-matched gripper materials, is in
`outputs/harvest_lift_limited/`, with the same files:

- `synchronized.mp4`: panorama, top RGB, wrist RGB and phase/status panel.
- `overview.mp4`, `top.mp4`, `wrist.mp4`: individual synchronized streams.
- `phase_*.png`: phase transition contact sheets.
- `controller_events.json`, `vision_trace.json`, `robot_trace.json`: control logs.
- `summary.json`, `validation.json`: outcome and actual video-frame checks.
- `evaluation_truth_only.json`: independent physical evaluation trace.

Every stream is rendered from the same simulation state and timestamp before
the next physics steps. Encoded frame counts and frame rates are checked with
ffprobe. A successful result requires both RGB bin confirmation by the controller
and an independent check that the detached/released fruit is physically in the bin.

This demonstration does not establish real robot strength, collision safety,
field reliability, fruit damage, cable endurance, or sim-to-real performance.

## Gripper correction and inspection

The original visible black transverse region was isolated to the source CAD's
`STS3215_gripper` mesh. It is not a newly added cross-link, and the grasp weld
constraint has no rendered geometry. `outputs/gripper_inspection/comparison.png`
shows the source geometry by color; its archived `original_model.xml` preserves
the original diagnostic model.

The first simulation did have a contact-model error: its visible 7 mm-radius
finger proxies were centered at CAD Z=987 mm, approximately 14–15 mm below the
actual inner-face centers. Thus its physical contact condition did not exactly
match the visible printed fingers. The corrected patches use a 3.5 mm radius,
are hidden from normal rendering, and are fitted inside the actual inner faces:
fixed X=8.07055 mm and moving X=-16.54892 mm at CAD q=0, near Y=500 mm.
The simulation TCP is now (-13.93, 503.5, 1001.77) mm in the CAD reference pose.
No original CAD part or Fusion assembly was modified.

`test_gripper.py` checks nominal angle conversion, that only the moving jaw
changes pose, invisible contact proxies, and fitted contact points within 0.1 mm
of the native STL surfaces. `render_gripper_cycle.py` creates a separate unloaded
full-open/close/open inspection video using the jaw actuator in a stationary-arm
fixture. The corrected harvesting run still uses the disclosed contact-gated
grasp assist and simplified stem; this patch is not hardware aperture calibration.

The corrected full run records 724 frames at 20 fps (36.2 seconds), with
controller and physical bin checks both passing. A second scene (seed 2026)
also completes after two seconds of black camera input. The unloaded inspection
video is `outputs/gripper_inspection/gripper_open_close.mp4` (9 seconds, 20 fps).

## Native Fusion audit and gradual gripper motion

`fusion_gripper_audit.py` runs inside Fusion against the native V9 F3D. It
exports the fixed finger, moving finger and STS3215 motor independently, captures
five opening positions in side/top views, and restores the original joint pose
and visibility without saving the source design. The joint must be driven in
the assembly context; native definition motion followed by `computeAll()` can
reset the displayed pose and is not a valid motion comparison.

`audit_gripper_import.py` compares these fresh native meshes with the original
V5 placement record, STEP-derived STL and compiled MuJoCo world vertices. Its
current report is `outputs/gripper_fusion_materials/import_audit.json`; the
earlier report remains in `outputs/fusion_gripper_audit/`. Bounds agree within
0.005 mm for the three principal meshes. Sampled surface discrepancies are at
most 0.281 mm, within the original STEP tessellation's declared 0.7 mm deflection;
these are software geometry comparisons, not hardware manufacturing accuracy.
The five native joint transforms agree with the MuJoCo jaw rotation. No motor
placement, scaling or duplicate-transform error was found. The native CAD motor
is gray. The previous simulation palette rendered the entire STS3215 mesh black;
the current materials restore the native gray appearance.

`OpeningTrajectory` accepts any 0..100% nominal goal and sends sampled quintic
smoothstep setpoints, with zero velocity/acceleration at the endpoints. Harvest
closure and opening each take 1.5 seconds; the release phase waits for opening
to finish before retracting. Contact can prevent the measured joint angle from
following the command, as shown separately on the video HUD. The disclosed
contact-gated grasp assist still uses a small contact-pose holding offset.

Run `render_gripper_cycle.py` to produce `outputs/gripper_fusion_materials/side_top.mp4`,
plus separate `side.mp4` and `top.mp4` streams. The 12.05-second unloaded clip
uses a slower four-second close and four-second open for inspection, with
81 distinct command values at 20 fps. Both views are rendered at the same state.
`opening_trace.json` records every frame's command and measured joint opening.
The arm is held by a stationary fixture; the jaw itself is actuator driven.

The material-only full harvesting run is 37.35 seconds (747 frames at 20 fps), with
both RGB and independent physical bin verification passing. The previous
seed-2026 blackout validation belongs to the previous command profile and is
retained as historical evidence rather than a current-profile result.

## Comparing the screenshot and video

The initial side-view video and Fusion side screenshot looked along opposite
directions. Also, the video's 50% **command** frame had a measured nominal
opening of about 56% because the actuator was moving; the native 50% screenshot
is a static 39-degree joint pose. Motor color, edge outlines and lighting further
amplify the appearance difference. The harvesting wrist view additionally uses
wide-angle perspective rather than the inspection views' orthographic cameras.

`match_gripper_views.py` writes
`outputs/gripper_fusion_materials/comparisons/comparison_*.png`
at actual nominal openings 0/50/100%, using the exact camera extrinsics and
orthographic span of the native Fusion screenshots. Each image places the
genuine Fusion screenshot on the left and MuJoCo on the right. Both the current
comparison and harvesting models use the same Fusion-derived materials. The
earlier diagnostic-only recoloring is retained in `outputs/gripper_visual_match/`.
These are static geometry comparisons, not additional harvesting videos.

## Fusion-matched gripper appearance

`fusion_appearance.py` reads the original STEP's per-body STYLED_ITEM color graph
instead of guessing a color from a name. It splits the original concatenated
visual triangles back into their 14 source bodies without retessellating,
scaling or moving them. The fixed finger, moving finger and motor are Steel -
Satin; the camera mount is cyan, PCB green, and optics/fasteners dark. Original
Fusion color values and render materials are stored separately in
`assets/fusion_gripper_materials.json`.

`assets/fusion_appearance_calibration.json` stores a display-response translation
fitted to the native side/top screenshots. The classic MuJoCo renderer does not
implement Fusion's complete satin/painted material shader. This fit and uniform
inspection lighting approximate the native visual effect while preserving the
original source colors as provenance; they are not measured hardware reflectance.
Fusion's edge outlines and CAD grid are not transferred. Orchard footage keeps
its outdoor lighting with the same translated robot materials.

`calibrate_fusion_appearance.py` is an offline robot-only inspection utility.
Its registered robot masks contain no fruit, orchard or basket and do not enter
the harvesting controller. No simulator segmentation or truth fields were added
to the controller's observations.

The enlarged side/top videos now use the actual Fusion camera extrinsics and
the same 200 x 160 mm orthographic span at 800 x 640 pixels per view. Both show
the same physics state. Stills are selected by measured nominal joint opening,
and the HUD reports both the command and actual opening. Previous source CAD,
screenshots and recordings are retained.

## Limited lift speed and acceleration

The user approved provisional **total platform** limits of 20 mm/s and
40 mm/s², pending vendor/measured loaded-speed data. These are configured in
`config.json` under `lift_motion_limits`; `build_scene.py` emits their defaults
from `LiftLimits` in `lift.py`. They are not manufacturer specifications.

`LiftTrajectory` generates continuous position, velocity and acceleration using
cosine acceleration/deceleration ramps with a constant-speed segment when the
travel allows it. It plans at 95% of the configured limits to leave tracking
margin. The reference is sampled at every 5 ms physics step, with each of the
two stages receiving half of the total platform height reference. The actual
qpos/qvel state is never clipped or teleported, and video timing stays at 20 fps.

The controller waits for the planned motion duration, measured height within
2 mm and encoder-derived platform speed below 1 mm/s before PREGRASP. Lift
timeout scales with planned travel time so a slower configured lift can finish.

`lift_trace.json` records every physics step's reference/actual height and
velocity. Actual acceleration is calculated from consecutive physical velocity
samples; solver `qacc` is kept separately as a diagnostic. `lift_validation.json`
checks actual platform speed throughout the run and actual acceleration during
the commanded LIFT phase, along with the planned trajectory bounds. The video
HUD displays measured platform speed and the configured limit. The recording
validator also checks that the arm waited for a stable platform.

`test_lift.py` verifies full 300 mm rise/lower physics, short trajectories,
out-of-stroke rejection and the stable-platform phase gate. Full-stroke tests
measured a maximum 19.001 mm/s and 37.461 mm/s² with the current estimated model.
These measurements validate this simulation, not loaded hardware performance.

The delivered limited-speed harvest is `outputs/harvest_lift_limited/`:
48.10 seconds, 962 frames at 20 fps, with successful RGB and physical bin checks.
Its LIFT phase lasts 11.55 seconds for 201.766 mm of platform travel. Measured
peaks are 19.0005 mm/s and 37.4595 mm/s² during lift. `lift_excerpt.mp4` is an
original-speed excerpt of the synchronized recording with 0.5 seconds of lead-in;
`lift_excerpt.json` records its source time range.
