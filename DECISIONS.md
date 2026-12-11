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
