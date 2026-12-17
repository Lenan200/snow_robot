"""Step 1 sample: static scene for sub-step 1.2 (ground, 3-step stairs, robot base, bin)."""
import numpy as np
import omni.usd
from pxr import Gf, UsdGeom

import isaacsim.core.experimental.utils.stage as stage_utils
from isaacsim.core.experimental.materials import PreviewSurfaceMaterial
from isaacsim.core.experimental.objects import Cube, DistantLight, GroundPlane
from isaacsim.core.experimental.prims import GeomPrim
from isaacsim.examples.base.base_sample_experimental import BaseSample

from .scene_config import CM, SCENE

SCENE_ROOT = "/World/scene"


def _hex_to_rgb(hex_color: str):
    """Convert '#RRGGBB' to an [r, g, b] list in 0..1."""
    h = hex_color.lstrip("#")
    return [int(h[i:i + 2], 16) / 255.0 for i in (0, 2, 4)]


def _add_static_box(path: str, size_m, center_m) -> Cube:
    """Create a static box (collision only, no rigid body); size and centre in metres, local to its parent."""
    box = Cube(
        paths=path,
        translations=np.array(center_m, dtype=float),
        sizes=[1.0],
        scales=np.array(size_m, dtype=float),
        reset_xform_op_properties=True,
    )
    GeomPrim(box.paths, apply_collision_apis=True)
    return box


class SnowRobotStep1(BaseSample):
    def __init__(self) -> None:
        super().__init__()

    def setup_scene(self) -> None:
        cfg = SCENE

        # Physics scene, ground and light (world level, not rotated)
        stage_utils.define_prim("/World/physicsScene", "PhysicsScene")
        GroundPlane("/World/groundPlane", positions=[0.0, 0.0, 0.0])
        DistantLight("/World/distantLight").set_intensities(cfg.light_intensity)

        # Scene root, rotated about world Z
        stage = omni.usd.get_context().get_stage()
        root = UsdGeom.Xform.Define(stage, SCENE_ROOT)
        UsdGeom.XformCommonAPI(root).SetRotate(Gf.Vec3f(0.0, 0.0, cfg.scene_yaw_deg))

        d, w, h = (v * CM for v in cfg.step_cm)  # step depth (x), width (y), rise (z)

        # Robot base: on the ground, centred on the origin, top level with the reference step's top
        fx, fy = (v * CM for v in cfg.base_footprint_cm)
        base_h = cfg.base_step_index * h
        _add_static_box(f"{SCENE_ROOT}/robot_base", (fx, fy, base_h), (0.0, 0.0, base_h / 2))

        # Stairs: x of the front edge of step 1, chosen so the reference step is centred on x = 0;
        # stairs centre in y, to the right (-Y) of the base
        x0 = -(cfg.base_step_index - 0.5) * d
        ys = -(fy / 2 + cfg.base_gap_cm * CM + w / 2)
        stage_utils.define_prim(f"{SCENE_ROOT}/stairs", "Xform")
        c_bottom = np.array(_hex_to_rgb(cfg.step_color_bottom_hex))
        c_top = np.array(_hex_to_rgb(cfg.step_color_top_hex))
        n = cfg.step_count
        for i in range(1, n + 1):
            hi = i * h  # each step is a solid block from the ground
            step = _add_static_box(f"{SCENE_ROOT}/stairs/step_{i}", (d, w, hi), (x0 + (i - 0.5) * d, ys, hi / 2))
            ratio = (i - 1) / (n - 1) if n > 1 else 0.0  # 0 = bottom step, 1 = top step
            color = (c_bottom + ratio * (c_top - c_bottom)).tolist()
            material = PreviewSurfaceMaterial(f"/World/Materials/step_{i}")
            material.set_input_values("diffuseColor", color)
            step.apply_visual_materials(material)

        # Bin: open box (floor + 4 walls) on the ground, against the right flank (-Y) of the stairs
        ix, iy, ih = (v * CM for v in cfg.bin_inner_cm)
        t = cfg.bin_wall_cm * CM
        f = cfg.bin_floor_cm * CM
        ox, oy = ix + 2 * t, iy + 2 * t  # outer footprint
        bx = x0 + (cfg.bin_step_index - 0.5) * d
        by = ys - w / 2 - cfg.bin_gap_cm * CM - oy / 2
        zc = f + ih / 2  # wall centre height
        stage_utils.define_prim(f"{SCENE_ROOT}/bin", "Xform")
        _add_static_box(f"{SCENE_ROOT}/bin/floor", (ox, oy, f), (bx, by, f / 2))
        _add_static_box(f"{SCENE_ROOT}/bin/wall_front", (t, oy, ih), (bx + ix / 2 + t / 2, by, zc))
        _add_static_box(f"{SCENE_ROOT}/bin/wall_back", (t, oy, ih), (bx - ix / 2 - t / 2, by, zc))
        _add_static_box(f"{SCENE_ROOT}/bin/wall_left", (ix, t, ih), (bx, by + iy / 2 + t / 2, zc))
        _add_static_box(f"{SCENE_ROOT}/bin/wall_right", (ix, t, ih), (bx, by - iy / 2 - t / 2, zc))

        print("[snow_robot] setup_scene - v1.2-c rotated scene + step colours")

    async def setup_post_load(self) -> None:
        print("[snow_robot] setup_post_load")
