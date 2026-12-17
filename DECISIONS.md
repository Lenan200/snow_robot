# DECISIONS.md - Decision log

## Environment
- D-001: Isaac Sim 6.2.0-rc.14, standalone install in ~/isaacsim.
- D-002: Isaac Lab version - TO CLARIFY (not needed for step 1).
- D-003: uv usage with standalone Isaac Sim - TO CLARIFY (extension runs in Isaac Sim's Python).

## Repository
- D-004: GitHub repo "snow_robot", public, Apache-2.0 license, created with gh.

## Step 1
- D-101: Extension lives in the repo: ~/robot_snow/exts/snow_robot.step1,
  launched with --ext-folder ~/robot_snow/exts (option A1).
- D-102: Arm = existing open-source model available in / easily imported into Isaac Sim.
  Starting with SO-101; may change after first tests (option B1).
- D-103: Reach check = Cartesian end-effector control with keyboard keys (option C, sub-step 1.4).
- D-104: Snow model chosen from step 1 (option D2); fallback to small rigid blocks if too heavy.
  Details TO CLARIFY in sub-step 1.2.
- D-105: Sub-steps, one commit each:
  1.1 repo skeleton + AGENTS.md + DECISIONS.md + empty hot-reload tile
  1.2 static scene: ground, cube, stair step, two snow patches, bin
  1.3 arm on the cube with the bucket
  1.4 reach check (Cartesian keyboard control)
- D-106: Examples base class = isaacsim.examples.base.base_sample_experimental.BaseSample,
  the only base sample shipped with Isaac Sim 6.2.

## Step 1.2
- D-104 (revised by D-111): snow = granular particles, in a separate sub-step 1.2b
  (PhysX PBD or Newton MPM, to be decided).
- D-107, D-108: superseded by D-112.
- D-109: Dimensions in a scene_config.py dataclass (M2a); bin = open box of 5 static walls (M3a).
- D-110: Bin 40 x 30 x 20 cm are inner dimensions; walls and floor 10 cm thick.
- D-111: Objects created with the Isaac Sim core experimental API driven by scene_config.py (M1a);
  local GroundPlane (G2); live tuning by hot reload + Property panel (H1 + H3); no snow in 1.2.
- D-112: Layout v2 (left/right seen from the bottom of the stairs, facing up): straight staircase
  of 3 steps, each 90 (width) x 38 (depth) x 18 (rise) cm; robot base 30 x 30 cm footprint on the
  ground, against the left flank, centred on the middle step's depth, top level with the middle
  step's top; bin on the ground against the right flank, centred on the middle step's depth,
  40 cm side parallel to the steps. Scene axes: origin on the ground under the robot base centre,
  +X up the stairs, +Y = left, +Z up.
- D-113: All scene objects under /World/scene, rotated 180 deg about Z (scene_yaw_deg, option R1).
  Stairs coloured with a gradient from #C9B6F2 (bottom) to #EDE6FF (top); base and bin default grey.
- D-114: Snow (sub-step 1.2b) = Newton implicit MPM in Isaac Lab 3.0, script scripts/snow_mpm.py
  (./isaaclab.sh -p) rebuilding stairs, base and bin from the same scene_config.py (option P1);
  5 cm of snow on the 3 steps; material = defaults of Newton's example_mpm_snow_ball.py.
  Arm for sub-step 1.3 = SO-101 (confirms D-102); PAROL6 kept as a candidate for step 2.
