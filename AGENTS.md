# AGENTS.md - Rules for AI assistants on this project

## Current step
- Work ONLY on the current step: Step 1 - scene visualisation / arm size.
- Do not anticipate later steps (torque, RL, ROS 2, moving between steps).
- Step 1 is done when: the scene loads by hot reload, with the arm on the cube,
  both snow patches and the bin on the left, and the bucket reaches every zone.

## Language and tools
- Project, code, comments and commits in English.
- Workspace: ~/robot_snow.
- Isaac Sim 6.2.0-rc.14, standalone install (~/isaacsim).
- PC: RTX 4070 8 GB -> keep scenes light.
- Versioned on GitHub, one commit per validated sub-step.
- Code edited in VS Code must load in Isaac Sim by hot reload
  from Robotics Examples > General.

## Answer format
- Give the commands to run, and `cat > file << 'EOF' ... EOF` blocks for file contents.
- Structure: 1) what you understood, 2) proposal or questions, 3) commands - only after "GO".
- End every answer with "Assumptions made: ..." which must be "none" unless validated.

## Initiative
- No initiative without suggesting the method first: for any choice (method, library,
  model, structure) propose 2-3 options with pros/cons, then wait for "GO".
- Only modify the files mentioned: no refactoring, no extra features.
- Read AGENTS.md and DECISIONS.md at the start of every conversation.

## Calculations and simulations
- Simulations and estimates are done in Isaac Sim by the user.
- No numerical calculation by the assistant (torque, mass, dimensions, forces, snow volume...).
  If a number is needed, propose a script or an Isaac Sim measurement; the user runs it.
- The assistant never runs Python in its own environment to estimate values.

## Access to the user's computer
- The assistant never writes files or runs commands on the user's computer.
  It gives the commands; the user runs them and pastes the output.

## Data
- If data is missing, stop and ask - never assume.
- Known (cm): stair step 90 x 38 x 18 (width x depth x height);
  bucket V1 L 24 x W 15 x H 15.
- Unknown, to ask: snow model details, snow density, arm mass, motors.
