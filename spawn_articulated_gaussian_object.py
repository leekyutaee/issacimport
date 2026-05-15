# ABOUTME: Spawns one articulated Gaussian object USD into a fresh Isaac Sim stage.
# ABOUTME: Saves an object-specific scene that Franka teleop can open directly.
#!/usr/bin/env python3
"""
Spawn an articulated Gaussian object into a fresh Isaac Sim stage.

This is the object-agnostic replacement for the older WiFi-only spawn helper.
"""

import argparse
from pathlib import Path

from isaacsim import SimulationApp


REPO_DIR = Path(__file__).resolve().parent
DEFAULT_SOURCE_OBJECT_PATH = "/object"
OBJECT_STATIC_FRICTION = 2.4
OBJECT_DYNAMIC_FRICTION = 1.8


def parse_args():
    parser = argparse.ArgumentParser(description="Spawn an articulated Gaussian object into a fresh Isaac Sim stage.")
    parser.add_argument("--object_name", required=True, help="Short object name used for scene/material names and default paths.")
    parser.add_argument("--output_dir", type=Path, default=None,
                        help="Output dir (default: <repo>/<object_name>)")
    parser.add_argument("--source_stage", type=Path, default=None)
    parser.add_argument("--source_object_path", default=DEFAULT_SOURCE_OBJECT_PATH)
    parser.add_argument("--wrapper_path", default=None)
    parser.add_argument("--object_x", type=float, default=0.62)
    parser.add_argument("--object_y", type=float, default=0.10)
    parser.add_argument("--object_z", type=float, default=0.30)
    parser.add_argument("--object_yaw_deg", type=float, default=0.0)
    parser.add_argument("--object_scale", type=float, default=None,
                        help="Uniform scale multiplier (mutually exclusive with --object_size_cm).")
    parser.add_argument("--object_size_cm", type=float, default=None,
                        help="Target longest-axis size in centimeters; scale is derived from the source bbox.")
    parser.add_argument("--save_scene", type=Path, default=None)
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--exit_after_setup", action="store_true")
    return parser.parse_args()


ARGS = parse_args()
if ARGS.object_scale is not None and ARGS.object_size_cm is not None:
    raise SystemExit("[ObjectSpawn] --object_scale 와 --object_size_cm 은 동시에 사용할 수 없습니다.")
if ARGS.object_scale is None and ARGS.object_size_cm is None:
    ARGS.object_scale = 1.0
OBJECT_TOKEN = "".join(ch if ch.isalnum() else "_" for ch in ARGS.object_name).strip("_") or "object"
if ARGS.output_dir is None:
    ARGS.output_dir = REPO_DIR / OBJECT_TOKEN
# 절대경로 강제: 상대경로면 wrapper reference 가 잘못된 곳을 가리킨다.
ARGS.output_dir = ARGS.output_dir.resolve()
SOURCE_STAGE = ARGS.source_stage
if SOURCE_STAGE is None:
    # Prefer Step3's patched output, then unpatched pickable, then fixed-base.
    patched = ARGS.output_dir / "articulated_gaussian_pickable_patched.usd"
    pickable = ARGS.output_dir / "articulated_gaussian_pickable.usd"
    static = ARGS.output_dir / "articulated_gaussian_physics_ready.usd"
    if patched.exists():
        SOURCE_STAGE = patched
    elif pickable.exists():
        SOURCE_STAGE = pickable
    else:
        SOURCE_STAGE = static
SOURCE_STAGE = SOURCE_STAGE.resolve()
if ARGS.save_scene is None:
    ARGS.save_scene = ARGS.output_dir / f"{OBJECT_TOKEN}_spawn_scene.usd"
if ARGS.wrapper_path is None:
    ARGS.wrapper_path = f"/World/{OBJECT_TOKEN}_Spawn"

simulation_app = SimulationApp({"headless": ARGS.headless})

import omni.usd
from isaacsim.core.api import World
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade


def ensure_source_stage_exists():
    if not SOURCE_STAGE.exists():
        raise FileNotFoundError(
            f"Source stage not found: {SOURCE_STAGE}\n"
            "Run pipeline_step2_isaacsim_physics_ready.py (and optionally Step3) first."
        )


# Make sure the output dir exists so the export step at the end doesn't fail.
ARGS.output_dir.mkdir(parents=True, exist_ok=True)


def set_or_add_translate(xformable, value):
    for op in xformable.GetOrderedXformOps():
        if op.GetOpType() == UsdGeom.XformOp.TypeTranslate:
            op.Set(Gf.Vec3d(*value))
            return
    xformable.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble).Set(Gf.Vec3d(*value))


def set_or_add_rotate_xyz(xformable, value):
    for op in xformable.GetOrderedXformOps():
        if op.GetOpType() == UsdGeom.XformOp.TypeRotateXYZ:
            op.Set(Gf.Vec3f(*value))
            return
    xformable.AddRotateXYZOp(UsdGeom.XformOp.PrecisionFloat).Set(Gf.Vec3f(*value))


def set_or_add_scale(xformable, value):
    for op in xformable.GetOrderedXformOps():
        if op.GetOpType() == UsdGeom.XformOp.TypeScale:
            op.Set(Gf.Vec3f(*value))
            return
    xformable.AddScaleOp(UsdGeom.XformOp.PrecisionFloat).Set(Gf.Vec3f(*value))


def create_spawned_reference(stage):
    wrapper_prim = stage.GetPrimAtPath(ARGS.wrapper_path)
    if wrapper_prim.IsValid():
        stage.RemovePrim(ARGS.wrapper_path)

    wrapper = UsdGeom.Xform.Define(stage, ARGS.wrapper_path)
    ref_name = ARGS.source_object_path.strip("/").split("/")[-1] or "object"
    spawned_object_path = f"{ARGS.wrapper_path}/{ref_name}"
    ref_prim = stage.DefinePrim(spawned_object_path)
    ref_prim.GetReferences().AddReference(
        assetPath=str(SOURCE_STAGE),
        primPath=Sdf.Path(ARGS.source_object_path),
    )

    for _ in range(30):
        simulation_app.update()

    return str(wrapper.GetPath()), spawned_object_path


def compute_subtree_extent_m(stage, root_path):
    """Return (extent_x, extent_y, extent_z) of the subtree at root_path in stage units (meters)."""
    root_prim = stage.GetPrimAtPath(root_path)
    if not root_prim.IsValid():
        raise RuntimeError(f"Cannot compute bbox; prim not found: {root_path}")
    bbox_cache = UsdGeom.BBoxCache(
        Usd.TimeCode.Default(),
        includedPurposes=[UsdGeom.Tokens.default_, UsdGeom.Tokens.render],
        useExtentsHint=True,
    )
    bbox = bbox_cache.ComputeWorldBound(root_prim)
    rng = bbox.ComputeAlignedRange()
    if rng.IsEmpty():
        raise RuntimeError(f"Computed bbox is empty for {root_path}; asset may not be loaded yet.")
    size = rng.GetSize()
    return float(size[0]), float(size[1]), float(size[2])


def resolve_uniform_scale(stage, spawned_object_path):
    """Resolve the uniform scale factor, deriving from --object_size_cm if requested."""
    if ARGS.object_size_cm is None:
        return float(ARGS.object_scale), None

    ext_x, ext_y, ext_z = compute_subtree_extent_m(stage, spawned_object_path)
    axis_names = ("x", "y", "z")
    extents = (ext_x, ext_y, ext_z)
    longest_idx = max(range(3), key=lambda i: extents[i])
    longest_axis = axis_names[longest_idx]
    longest_extent_m = extents[longest_idx]
    if longest_extent_m <= 0.0:
        raise RuntimeError(
            f"[ObjectSpawn] Source extents are degenerate: x={ext_x:.4f} y={ext_y:.4f} z={ext_z:.4f}"
        )
    target_m = float(ARGS.object_size_cm) / 100.0
    scale = target_m / longest_extent_m
    info = {
        "longest_axis": longest_axis,
        "extents_m": (ext_x, ext_y, ext_z),
        "longest_extent_m": longest_extent_m,
        "target_m": target_m,
        "scale": scale,
    }
    return scale, info


def place_wrapper(stage, wrapper_path, spawned_object_path):
    wrapper_prim = stage.GetPrimAtPath(wrapper_path)
    if not wrapper_prim.IsValid():
        raise RuntimeError(f"Wrapper prim not found: {wrapper_path}")

    scale, size_info = resolve_uniform_scale(stage, spawned_object_path)

    xformable = UsdGeom.Xformable(wrapper_prim)
    set_or_add_translate(xformable, (ARGS.object_x, ARGS.object_y, ARGS.object_z))
    set_or_add_rotate_xyz(xformable, (0.0, 0.0, float(ARGS.object_yaw_deg)))
    set_or_add_scale(xformable, (scale, scale, scale))

    if size_info is not None:
        ex, ey, ez = size_info["extents_m"]
        print(
            f"[ObjectSpawn] source bbox (m): x={ex:.4f}, y={ey:.4f}, z={ez:.4f} "
            f"→ longest axis = {size_info['longest_axis'].upper()} ({size_info['longest_extent_m']:.4f} m)"
        )
        print(
            f"[ObjectSpawn] target longest-axis size = {ARGS.object_size_cm:.2f} cm "
            f"→ uniform scale = {scale:.6f}"
        )
    return scale


def create_physics_material(stage, material_path, static_friction, dynamic_friction, restitution=0.0):
    material_prim = stage.DefinePrim(Sdf.Path(material_path), "Material")
    material_api = UsdPhysics.MaterialAPI.Apply(material_prim)
    material_api.CreateStaticFrictionAttr(float(static_friction)).Set(float(static_friction))
    material_api.CreateDynamicFrictionAttr(float(dynamic_friction)).Set(float(dynamic_friction))
    material_api.CreateRestitutionAttr(float(restitution)).Set(float(restitution))
    return material_path


def bind_physics_material(prim, material_path):
    try:
        from omni.physx.scripts import utils as physx_utils

        physx_utils.add_physics_material_to_prim(prim.GetStage(), prim, material_path)
        return
    except Exception:
        pass

    material = UsdShade.Material(prim.GetStage().GetPrimAtPath(material_path))
    UsdShade.MaterialBindingAPI.Apply(prim).Bind(material)


def apply_material_to_collision_subtree(stage, root_path, material_path):
    root_prim = stage.GetPrimAtPath(root_path)
    if not root_prim.IsValid():
        return 0
    count = 0
    for prim in Usd.PrimRange(root_prim):
        if not prim.HasAPI(UsdPhysics.CollisionAPI):
            continue
        enabled_attr = prim.GetAttribute("physics:collisionEnabled")
        if enabled_attr and enabled_attr.HasAuthoredValueOpinion() and enabled_attr.Get() is False:
            continue
        bind_physics_material(prim, material_path)
        count += 1
    return count


def main():
    ensure_source_stage_exists()

    world = World(
        stage_units_in_meters=1.0,
        physics_dt=1.0 / 60.0,
        rendering_dt=1.0 / 60.0,
    )
    stage = omni.usd.get_context().get_stage()
    if not stage.GetPrimAtPath("/World/defaultGroundPlane").IsValid():
        world.scene.add_default_ground_plane()

    world.reset()
    wrapper_path, spawned_object_path = create_spawned_reference(stage)
    applied_scale = place_wrapper(stage, wrapper_path, spawned_object_path)
    object_material = create_physics_material(
        stage,
        f"/World/PhysicsMaterials/{OBJECT_TOKEN}_GripMaterial",
        static_friction=OBJECT_STATIC_FRICTION,
        dynamic_friction=OBJECT_DYNAMIC_FRICTION,
    )
    object_material_count = apply_material_to_collision_subtree(stage, wrapper_path, object_material)

    warmup_steps = 5 if ARGS.exit_after_setup else 60
    for _ in range(warmup_steps):
        world.step(render=True)

    if ARGS.save_scene:
        stage.Export(str(ARGS.save_scene))
        print(f"[ObjectSpawn] saved scene: {ARGS.save_scene}")

    print(f"[ObjectSpawn] object: {ARGS.object_name}")
    print(f"[ObjectSpawn] source stage: {SOURCE_STAGE}")
    print(f"[ObjectSpawn] wrapper path: {wrapper_path}")
    print(f"[ObjectSpawn] spawned object path: {spawned_object_path}")
    print(
        "[ObjectSpawn] transform: "
        f"xyz=({ARGS.object_x:.3f}, {ARGS.object_y:.3f}, {ARGS.object_z:.3f}), "
        f"yaw={ARGS.object_yaw_deg:.1f}, scale={applied_scale:.6f}"
    )
    print(
        "[ObjectSpawn] friction tuning: "
        f"object_colliders={object_material_count} (mu_s={OBJECT_STATIC_FRICTION}, mu_d={OBJECT_DYNAMIC_FRICTION})"
    )

    if ARGS.exit_after_setup:
        return

    while simulation_app.is_running():
        world.step(render=True)


if __name__ == "__main__":
    try:
        main()
    finally:
        simulation_app.close()
