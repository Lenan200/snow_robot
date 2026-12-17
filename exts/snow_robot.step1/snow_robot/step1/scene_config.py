"""Scene configuration for Step 1 (all user-given values, in centimetres).

Scene axes (inside /World/scene): origin on the ground under the robot base centre,
+X up the stairs, +Y = left (seen from the bottom of the stairs, facing up), +Z up.
The whole scene is rotated by scene_yaw_deg about the world Z axis.
Used by the Isaac Sim tile (sample.py) and by the Newton MPM script (scripts/snow_mpm.py).
Edit a value, press Ctrl+S, then LOAD the tile again (hot reload).
"""
from dataclasses import dataclass

CM = 0.01  # centimetres -> metres (stage units)


@dataclass(frozen=True)
class SceneConfig:
    # Rotation of the whole scene about world Z, in degrees - D-113
    scene_yaw_deg: float = 180.0
    # Each stair step (x depth, y width, z rise) - real measurement, D-112
    step_cm: tuple = (38.0, 90.0, 18.0)
    step_count: int = 3
    # Step colour gradient, bottom step -> top step (hex sRGB) - D-113
    step_color_bottom_hex: str = "#C9B6F2"
    step_color_top_hex: str = "#EDE6FF"
    # Robot base footprint (x, y); its height is derived so that its top is level
    # with the top of step number base_step_index - D-112
    base_footprint_cm: tuple = (30.0, 30.0)
    base_step_index: int = 2       # 2 = middle step; base centred on this step's depth
    base_gap_cm: float = 0.0       # gap between base and the left flank of the stairs (0 = against it)
    # Bin inner size (x, y, z); the 40 cm side is parallel to the steps (y) - D-112
    bin_inner_cm: tuple = (30.0, 40.0, 20.0)
    bin_wall_cm: float = 10.0      # side wall thickness - D-110
    bin_floor_cm: float = 10.0     # floor thickness - D-110
    bin_gap_cm: float = 0.0        # gap between bin outer wall and the right flank (0 = against it)
    bin_step_index: int = 2        # bin centred on this step's depth - D-112
    # Snow layer (Newton MPM script only) - sub-step 1.2b, N1 / N2
    snow_on_steps: tuple = (1, 2, 3)  # steps covered with snow
    snow_depth_cm: float = 5.0        # layer thickness on top of each step
    # Distant light intensity (value from the NVIDIA Isaac Sim quickstart)
    light_intensity: float = 300.0


SCENE = SceneConfig()
