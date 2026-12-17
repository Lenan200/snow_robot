"""Sub-step 1.2b: snow on the stair steps, simulated with Newton implicit MPM in Isaac Lab 3.0.

Rebuilds the static scene (stairs, robot base, bin) from the same scene_config.py as the
Isaac Sim tile (D-114, option P1) and adds a snow layer on top of the selected steps.
Structure follows IsaacLab/examples/mpm/newton_mpm_granular.py (Isaac Lab v3.0.0).

Run:
    cd ~/IsaacLab
    ./isaaclab.sh -p ~/snow_robot/scripts/snow_mpm.py --max_steps 600
"""
from __future__ import annotations

import argparse
import importlib.util
import math
import sys
from pathlib import Path

from isaaclab.app import add_launcher_args, launch_simulation

parser = argparse.ArgumentParser(description="Snow Robot - Newton MPM snow on the stairs.")
parser.add_argument("--max_steps", type=int, default=-1, help="Stop after this many frames; negative runs forever.")
parser.add_argument("--voxel_size", type=float, default=0.1, help="MPM grid voxel size [m] (example default 0.1).")
parser.add_argument("--substeps", type=int, default=1, help="Solver substeps per frame.")
add_launcher_args(parser)
parser.set_defaults(visualizer=["newton_gl"])
args_cli = parser.parse_args()

# --- Shared scene configuration: single source of truth (D-114, N5a) ---
_CFG_PATH = Path(__file__).resolve().parents[1] / "exts/snow_robot.step1/snow_robot/step1/scene_config.py"
_spec = importlib.util.spec_from_file_location("snow_scene_config", _CFG_PATH)
_scene_config = importlib.util.module_from_spec(_spec)
sys.modules["snow_scene_config"] = _scene_config
_spec.loader.exec_module(_scene_config)
SCENE = _scene_config.SCENE
CM = _scene_config.CM

# --- Simulation and solver settings (copied from the Isaac Lab granular example) ---
FPS = 100.0
GRAVITY = (0.0, 0.0, -9.81)
VOXEL_SIZE = float(args_cli.voxel_size)
GRID_TYPE = "fixed"
GRID_PADDING = 48
MAX_ACTIVE_CELL_COUNT = 1 << 18
PARTICLES_PER_VOXEL_AXIS = 2.0
PARTICLE_SPACING = VOXEL_SIZE / PARTICLES_PER_VOXEL_AXIS
PARTICLE_JITTER = PARTICLE_SPACING
COLLIDER_MARGIN = PARTICLE_SPACING
COLLIDER_FRICTION = 0.1  # value used by the Isaac Lab granular example

# --- Snow material: defaults of Newton's example_mpm_snow_ball.py (N3a) ---
SNOW_YOUNG_MODULUS = 1.4e6
SNOW_MATERIAL = dict(
    density=400.0,
    young_modulus=SNOW_YOUNG_MODULUS,
    poisson_ratio=0.3,
    friction=0.5,
    damping=0.01 * SNOW_YOUNG_MODULUS,  # Isaac Lab docs: damping is authored as damping * young_modulus
    yield_pressure=1.4e6,
    tensile_yield_ratio=0.2,
    yield_stress=0.0,
    hardening=5.0,
    dilatancy=1.0,
)
SNOW_COLOR = (0.95, 0.95, 1.0)

# --- Viewer camera (free to adjust) ---
CAMERA_EYE = (2.5, -2.5, 1.8)
CAMERA_TARGET = (0.0, 0.0, 0.3)


def _hex_to_rgb(hex_color: str):
    """Convert '#RRGGBB' to an (r, g, b) tuple in 0..1."""
    h = hex_color.lstrip("#")
    return tuple(int(h[i:i + 2], 16) / 255.0 for i in (0, 2, 4))


def _rotate_xy(x: float, y: float, yaw_deg: float):
    """Rotate a point about world Z."""
    a = math.radians(yaw_deg)
    c, s = math.cos(a), math.sin(a)
    return c * x - s * y, s * x + c * y


def _yaw_quat(yaw_deg: float):
    """Quaternion (x, y, z, w) for a rotation about Z, same order as the Isaac Lab example."""
    a = math.radians(yaw_deg) / 2.0
    return (0.0, 0.0, math.sin(a), math.cos(a))


def scene_layout():
    """Return (boxes, snow_regions) in scene axes, same geometry as the Isaac Sim tile (sample.py).

    boxes: list of (name, size_m, center_m, rgb or None)
    snow_regions: list of (name, lower_m, upper_m)
    """
    cfg = SCENE
    d, w, h = (v * CM for v in cfg.step_cm)
    fx, fy = (v * CM for v in cfg.base_footprint_cm)
    boxes = []

    base_h = cfg.base_step_index * h
    boxes.append(("robot_base", (fx, fy, base_h), (0.0, 0.0, base_h / 2), None))

    x0 = -(cfg.base_step_index - 0.5) * d
    ys = -(fy / 2 + cfg.base_gap_cm * CM + w / 2)
    c_bottom = _hex_to_rgb(cfg.step_color_bottom_hex)
    c_top = _hex_to_rgb(cfg.step_color_top_hex)
    n = cfg.step_count
    for i in range(1, n + 1):
        hi = i * h
        ratio = (i - 1) / (n - 1) if n > 1 else 0.0
        color = tuple(cb + ratio * (ct - cb) for cb, ct in zip(c_bottom, c_top))
        boxes.append((f"step_{i}", (d, w, hi), (x0 + (i - 0.5) * d, ys, hi / 2), color))

    ix, iy, ih = (v * CM for v in cfg.bin_inner_cm)
    t = cfg.bin_wall_cm * CM
    f = cfg.bin_floor_cm * CM
    ox, oy = ix + 2 * t, iy + 2 * t
    bx = x0 + (cfg.bin_step_index - 0.5) * d
    by = ys - w / 2 - cfg.bin_gap_cm * CM - oy / 2
    zc = f + ih / 2
    boxes.append(("bin_floor", (ox, oy, f), (bx, by, f / 2), None))
    boxes.append(("bin_wall_front", (t, oy, ih), (bx + ix / 2 + t / 2, by, zc), None))
    boxes.append(("bin_wall_back", (t, oy, ih), (bx - ix / 2 - t / 2, by, zc), None))
    boxes.append(("bin_wall_left", (ix, t, ih), (bx, by + iy / 2 + t / 2, zc), None))
    boxes.append(("bin_wall_right", (ix, t, ih), (bx, by - iy / 2 - t / 2, zc), None))

    snow = []
    s = cfg.snow_depth_cm * CM
    for i in cfg.snow_on_steps:
        lower = (x0 + (i - 1) * d, ys - w / 2, i * h)
        upper = (x0 + i * d, ys + w / 2, i * h + s)
        snow.append((f"snow_{i}", lower, upper))
    return boxes, snow


def _world_aabb(lower, upper, yaw_deg):
    """Axis-aligned bounds of a scene-axes box after rotation about Z (exact for multiples of 90 deg)."""
    corners = [_rotate_xy(x, y, yaw_deg) for x in (lower[0], upper[0]) for y in (lower[1], upper[1])]
    xs = [c[0] for c in corners]
    ys = [c[1] for c in corners]
    return (min(xs), min(ys), lower[2]), (max(xs), max(ys), upper[2])


def create_visualizer_cfgs():
    """Newton GL viewer showing the MPM particles (as in the Isaac Lab example)."""
    if not any(v in (args_cli.visualizer or []) for v in ("newton", "newton_gl", "newton_rtx")):
        return []
    from isaaclab_visualizers.newton import NewtonGLVisualizerCfg, NewtonRTXVisualizerCfg

    cfgs = []
    for name in args_cli.visualizer or []:
        if name not in {"newton", "newton_gl", "newton_rtx"}:
            continue
        cfg_type = NewtonRTXVisualizerCfg if name == "newton_rtx" else NewtonGLVisualizerCfg
        particle_options = {} if name == "newton_rtx" else {"show_particles": True, "particle_color": SNOW_COLOR}
        cfgs.append(cfg_type(eye=CAMERA_EYE, lookat=CAMERA_TARGET, **particle_options))
    return cfgs


def create_sim_cfg():
    """Isaac Lab simulation config driven by the Newton MPM manager."""
    from isaaclab_newton.physics import MPMSolverCfg, NewtonCfg

    import isaaclab.sim as sim_utils

    return sim_utils.SimulationCfg(
        dt=1.0 / FPS,
        device=args_cli.device,
        gravity=GRAVITY,
        visualizer_cfgs=create_visualizer_cfgs(),
        physics=NewtonCfg(
            solver_cfg=MPMSolverCfg(
                voxel_size=VOXEL_SIZE,
                grid_type=GRID_TYPE,
                grid_padding=GRID_PADDING,
                max_active_cell_count=MAX_ACTIVE_CELL_COUNT,
            ),
            num_substeps=args_cli.substeps,
        ),
    )


def create_scene_cfg():
    """Declarative Isaac Lab scene: static colliders from scene_config + one MPM snow object per step."""
    from isaaclab_newton.assets import MPMObjectCfg
    from isaaclab_newton.sim.schemas import NewtonCollisionCfg
    from isaaclab_newton.sim.spawners.mpm import MPMGridCfg
    from isaaclab_newton.sim.spawners.mpm.mpm_cfg import MPMParticleMaterialCfg

    import isaaclab.sim as sim_utils
    from isaaclab.assets import AssetBaseCfg
    from isaaclab.scene import InteractiveSceneCfg
    from isaaclab.sim.spawners.materials import UsdPhysicsRigidBodyMaterialCfg
    from isaaclab.utils import configclass

    yaw = SCENE.scene_yaw_deg
    if abs(math.remainder(yaw, 90.0)) > 1e-6:
        raise ValueError(f"scene_yaw_deg must be a multiple of 90 for the MPM script (got {yaw}).")
    rot = _yaw_quat(yaw)
    boxes, snow = scene_layout()

    attrs = {
        "ground": AssetBaseCfg(prim_path="/World/Ground", spawn=sim_utils.GroundPlaneCfg()),
        "dome_light": AssetBaseCfg(
            prim_path="/World/DomeLight",
            spawn=sim_utils.DomeLightCfg(intensity=2500.0, color=(0.78, 0.78, 0.78)),
        ),
    }

    for name, size, center, color in boxes:
        wx, wy = _rotate_xy(center[0], center[1], yaw)
        visual = sim_utils.PreviewSurfaceCfg(diffuse_color=color) if color is not None else None
        attrs[name] = AssetBaseCfg(
            prim_path=f"/World/Scene/{name}",
            spawn=sim_utils.CuboidCfg(
                size=size,
                collision_props=[
                    sim_utils.UsdPhysicsCollisionCfg(collision_enabled=True),
                    NewtonCollisionCfg(contact_margin=COLLIDER_MARGIN),
                ],
                physics_material=UsdPhysicsRigidBodyMaterialCfg(
                    static_friction=COLLIDER_FRICTION,
                    dynamic_friction=COLLIDER_FRICTION,
                ),
                visual_material=visual,
            ),
            init_state=AssetBaseCfg.InitialStateCfg(pos=(wx, wy, center[2]), rot=rot),
        )

    for name, lower, upper in snow:
        lo, hi = _world_aabb(lower, upper, yaw)
        attrs[name] = MPMObjectCfg(
            prim_path="{ENV_REGEX_NS}/" + name.capitalize(),
            spawn=MPMGridCfg(
                lower=lo,
                upper=hi,
                voxel_size=VOXEL_SIZE,
                particles_per_cell=PARTICLES_PER_VOXEL_AXIS,
                particle_placement="cell_center",
                jitter=PARTICLE_JITTER,
                visual_color=SNOW_COLOR,
                material=MPMParticleMaterialCfg(**SNOW_MATERIAL),
            ),
        )

    snow_scene_cfg = configclass(type("SnowSceneCfg", (InteractiveSceneCfg,), attrs))
    return snow_scene_cfg(num_envs=1, env_spacing=0.0), [name for name, _, _ in snow]


def keep_running(sim, count: int) -> bool:
    if args_cli.max_steps >= 0 and count >= args_cli.max_steps:
        return False
    return sim.is_running()


def run_simulator(sim, scene) -> None:
    sim_dt = sim.get_physics_dt()
    count = 0
    while keep_running(sim, count):
        sim.step(render=False)
        scene.update(sim_dt)
        if sim.is_rendering:
            sim.render()
        count += 1


def main() -> None:
    sim_cfg = create_sim_cfg()
    with launch_simulation(sim_cfg, args_cli):
        import isaaclab.sim as sim_utils
        from isaaclab.scene import InteractiveScene

        sim = sim_utils.SimulationContext(sim_cfg)
        sim.set_camera_view(eye=CAMERA_EYE, target=CAMERA_TARGET)
        scene_cfg, snow_names = create_scene_cfg()
        scene = InteractiveScene(scene_cfg)
        sim.reset()
        for name in snow_names:
            obj = scene[name]
            print(f"[snow_robot] {name}: {obj.num_instances * obj.particles_per_object} particles", flush=True)
        print(f"[snow_robot] snow_mpm ready - voxel_size {VOXEL_SIZE} m", flush=True)
        run_simulator(sim, scene)


if __name__ == "__main__":
    main()
