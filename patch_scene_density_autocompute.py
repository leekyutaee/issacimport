# ABOUTME: Patch a spawned-object USD scene so PhysX auto-computes mass/inertia/CoM from collision geometry.
# ABOUTME: Object-agnostic — strips explicit mass/inertia on rigid bodies that have collision children, then sets density only.
#!/usr/bin/env python3
"""
Pipeline position: insert this step BETWEEN pipeline_step2_isaacsim_physics_ready.py
and spawn_articulated_gaussian_object.py — i.e. patch the per-object source USD
(`articulated_gaussian_pickable.usd`), NOT the final spawn_scene.usd.

Patching the source USD before spawn means the wrapper's scale (set by
spawn_articulated_gaussian_object.py via --object_scale or --object_size_cm) is
applied AFTER the density attribute. PhysX then auto-computes mass/inertia/CoM
at simulation time using the world-space (= post-scale) collision volume ×
density.

Recommended workflow (object_name shortcut):

  # (a) patch — defaults to <repo>/<object_name>/articulated_gaussian_pickable.usd
  python patch_scene_density_autocompute.py --object_name wifi --density 700

  # (b) spawn — auto-picks the patched USD if present
  python spawn_articulated_gaussian_object.py --object_name wifi \
      --object_x 0.72 --object_y 0.2 --object_z 0.3 --object_size_cm 15 \
      --headless --exit_after_setup

  # (c) teleop
  python franka_teleop_ui.py --object_name wifi

What this script does, in order:
  1. Auto-detect every object by finding PhysicsArticulationRootAPI prims.
  2. Under each object, find every RigidBody that has at least one collision Mesh
     descendant (this naturally skips dummy ArticulationRoot links like `base`
     that carry mass=0.001 but no collider).
  3. Strip authored physics:mass / diagonalInertia / centerOfMass / principalAxes
     so PhysX auto-computes them at runtime from collision geometry × density.
  4. Apply density (either --density directly, or --target-mass derived).
  5. Add linearDamping / angularDamping (kills balloon-like jitter from
     contacts not bleeding off energy) and bump articulation solver
     velocity-iteration count (default 1 → 4) for contact stability.

Tuning:
  - Start with --density 700 (typical electronics/plastic mix).
  - Launch teleop, click the link in IsaacSim Property panel, read the auto-
    computed Mass. Adjust density linearly: density_new = density_old × (target / measured).
  - Re-run the patcher with the new density (overwrites _patched.usd in place
    when --output points to the same file; .bak created on first run).

Object-agnostic: works for wifi / bottle / spray / toolbox or any future object,
as long as step1+step2 pipeline produced an `articulated_gaussian_pickable.usd`
with PhysicsArticulationRootAPI on the dummy `base` link.

⚠️ --target-mass mode caveat: measured volume is mesh-local (pre-spawn-scale).
If spawn applies wrapper scale=S, actual PhysX mass = target × S^3. Use
--density directly when spawn scale != 1.0.
"""

import argparse
import shutil
import sys
from pathlib import Path

try:
    from pxr import Sdf, Usd, UsdGeom, UsdPhysics
except ImportError:
    sys.stderr.write(
        "pxr 모듈을 찾을 수 없음. Isaac Sim 번들 python을 쓰거나 "
        "`pip install usd-core` 먼저 해주세요.\n"
    )
    raise


EXPLICIT_MASS_ATTRS = (
    "physics:mass",
    "physics:diagonalInertia",
    "physics:centerOfMass",
    "physics:principalAxes",
)


REPO_DIR = Path(__file__).resolve().parent


def parse_args():
    p = argparse.ArgumentParser(description="Density-only auto-compute patcher (object-agnostic).")
    p.add_argument("--object_name", default=None,
                   help="Object name. If --stage is omitted, defaults to <repo>/<object_name>/articulated_gaussian_pickable.usd. "
                        "If --output is omitted, defaults to <stage_dir>/<stem>_patched.usd.")
    p.add_argument("--stage", type=Path, default=None, help="Input USD path (default derived from --object_name)")
    p.add_argument("--output", type=Path, default=None,
                   help="Output USD (default: <stage_dir>/<stem>_patched.usd, or in-place + .bak if --object_name omitted)")
    p.add_argument("--object-root", type=str, default=None,
                   help="Limit patching to this prim subtree (default: every articulation root in the stage)")
    p.add_argument("--density", type=float, default=700.0,
                   help="kg/m^3 to assign uniformly (used when --target-mass is not given)")
    p.add_argument("--target-mass", type=float, default=None,
                   help=("Per-object total mass (kg). Density derived as target / measured_volume. "
                         "⚠️ WARNING: 측정 부피는 mesh-local 좌표 기준이라 spawn 단계에서 wrapper에 "
                         "scale=S 가 씌워지면 실제 PhysX 계산 mass = target × S^3 로 줄어듦. "
                         "spawn scale 안 쓸 때(=1.0)만 정확. 아니면 --density 직접 지정 권장."))
    p.add_argument("--linear-damping", type=float, default=0.05)
    p.add_argument("--angular-damping", type=float, default=0.05)
    p.add_argument("--velocity-iter", type=int, default=4,
                   help="Articulation solverVelocityIterationCount lower bound")
    p.add_argument("--dry-run", action="store_true",
                   help="Print planned changes without writing the USD")
    p.add_argument("--no-backup", action="store_true",
                   help="Skip the .bak file when overwriting in place")
    p.add_argument("--no-damping", action="store_true",
                   help="Do not touch linear/angular damping (only patch mass/inertia)")
    args = p.parse_args()
    if args.stage is None:
        if not args.object_name:
            p.error("--stage 또는 --object_name 둘 중 하나는 반드시 지정해야 합니다.")
        args.stage = REPO_DIR / args.object_name / "articulated_gaussian_pickable.usd"
    if args.output is None and args.object_name:
        args.output = args.stage.with_name(f"{args.stage.stem}_patched.usd")
    args.stage = args.stage.resolve()
    if args.output is not None:
        args.output = args.output.resolve()
    return args


def find_object_roots(stage):
    """Each spawned object is the parent prim of an ArticulationRoot."""
    roots = []
    for prim in stage.Traverse():
        if "PhysicsArticulationRootAPI" in prim.GetAppliedSchemas():
            parent = prim.GetParent()
            obj_root = parent.GetPath() if parent and parent.IsValid() else prim.GetPath()
            if obj_root not in roots:
                roots.append(obj_root)
    return roots


def collect_rigid_bodies_with_collisions(stage, root_path):
    """Return list of (rigid_body_prim, [collision_mesh_prims]) under root_path."""
    root = stage.GetPrimAtPath(root_path)
    if not root.IsValid():
        return []
    out = []
    for prim in Usd.PrimRange(root):
        if "PhysicsRigidBodyAPI" not in prim.GetAppliedSchemas():
            continue
        meshes = []
        for d in Usd.PrimRange(prim):
            if d == prim:
                continue
            if (
                "PhysicsCollisionAPI" in d.GetAppliedSchemas()
                and d.IsA(UsdGeom.Mesh)
            ):
                meshes.append(d)
        if meshes:
            out.append((prim, meshes))
    return out


def mesh_volume(mesh_prim):
    """Closed-mesh volume via divergence theorem.

    Each VHACD part is a closed convex hull, so abs(signed volume) is the true
    volume even if normals are inverted. For non-watertight meshes the result is
    a best-effort approximation — patcher reports total volume so the user can
    sanity-check.
    """
    mesh = UsdGeom.Mesh(mesh_prim)
    pts = mesh.GetPointsAttr().Get()
    counts = mesh.GetFaceVertexCountsAttr().Get()
    indices = mesh.GetFaceVertexIndicesAttr().Get()
    if not pts or not counts or not indices:
        return 0.0
    pts = [tuple(p) for p in pts]
    vol = 0.0
    idx = 0
    for c in counts:
        for i in range(1, c - 1):
            a = pts[indices[idx]]
            b = pts[indices[idx + i]]
            cc = pts[indices[idx + i + 1]]
            vol += (
                a[0] * (b[1] * cc[2] - b[2] * cc[1])
                + a[1] * (b[2] * cc[0] - b[0] * cc[2])
                + a[2] * (b[0] * cc[1] - b[1] * cc[0])
            ) / 6.0
        idx += c
    return abs(vol)


def patch_object(stage, root_path, args):
    bodies = collect_rigid_bodies_with_collisions(stage, root_path)
    if not bodies:
        print(f"[patch] {root_path}: no rigid bodies with colliders → skip")
        return

    # Per-body volumes
    volumes = [sum(mesh_volume(m) for m in cols) for _, cols in bodies]
    total_volume = sum(volumes)

    if args.target_mass is not None:
        if total_volume <= 0:
            raise RuntimeError(
                f"{root_path}: total collision volume is 0 — cannot derive density from target mass"
            )
        density = args.target_mass / total_volume
        print(
            f"[patch] {root_path}: target_mass={args.target_mass} kg, "
            f"vol={total_volume:.6f} m^3 → density={density:.2f} kg/m^3"
        )
        print(
            "[patch] ⚠️  부피는 mesh-local 기준임. spawn 단계에서 wrapper에 scale=S가 씌워지면 "
            f"PhysX 실제 mass = {args.target_mass} × S^3. spawn scale != 1.0 이면 --density로 직접 지정 권장."
        )
    else:
        density = args.density
        est = density * total_volume
        print(
            f"[patch] {root_path}: density={density} kg/m^3, "
            f"vol={total_volume:.6f} m^3 → estimated total mass≈{est:.3f} kg"
        )

    for (body, _cols), vol in zip(bodies, volumes):
        path = body.GetPath()
        old_mass_attr = body.GetAttribute("physics:mass")
        old_mass = old_mass_attr.Get() if old_mass_attr and old_mass_attr.HasAuthoredValue() else None
        new_mass_est = density * vol

        if args.dry_run:
            print(
                f"   {path}: vol={vol * 1e6:.2f} cm^3  "
                f"old_mass={old_mass}  → new_mass≈{new_mass_est:.4f} kg "
                f"(would clear {[a for a in EXPLICIT_MASS_ATTRS if body.GetAttribute(a) and body.GetAttribute(a).HasAuthoredValue()]})"
            )
            continue

        for a_name in EXPLICIT_MASS_ATTRS:
            a = body.GetAttribute(a_name)
            if a and a.HasAuthoredValue():
                a.Clear()

        UsdPhysics.MassAPI.Apply(body)
        mass_api = UsdPhysics.MassAPI(body)
        density_attr = mass_api.GetDensityAttr() or mass_api.CreateDensityAttr()
        density_attr.Set(float(density))

        if not args.no_damping:
            for ad_name, ad_val in (
                ("physxRigidBody:linearDamping", args.linear_damping),
                ("physxRigidBody:angularDamping", args.angular_damping),
            ):
                attr = body.GetAttribute(ad_name)
                if not attr or not attr.IsValid():
                    attr = body.CreateAttribute(ad_name, Sdf.ValueTypeNames.Float)
                attr.Set(float(ad_val))

        print(
            f"   {path}: vol={vol * 1e6:.2f} cm^3  "
            f"old_mass={old_mass}  → density={density:.1f} (new_mass≈{new_mass_est:.4f} kg)"
        )


def patch_articulation_solvers(stage, args):
    for prim in stage.Traverse():
        if "PhysicsArticulationRootAPI" not in prim.GetAppliedSchemas():
            continue
        attr_name = "physxArticulation:solverVelocityIterationCount"
        attr = prim.GetAttribute(attr_name)
        cur = attr.Get() if attr and attr.HasAuthoredValue() else None
        target = max(int(args.velocity_iter), int(cur) if cur is not None else 0)
        if cur == target:
            continue
        if args.dry_run:
            print(f"[patch] {prim.GetPath()}: velocityIter {cur} → {target} (dry-run)")
            continue
        if not attr or not attr.IsValid():
            attr = prim.CreateAttribute(attr_name, Sdf.ValueTypeNames.UInt)
        attr.Set(target)
        print(f"[patch] {prim.GetPath()}: velocityIter {cur} → {target}")


def main():
    args = parse_args()
    if not args.stage.exists():
        sys.exit(f"Input stage not found: {args.stage}")

    output = args.output or args.stage
    in_place = output.resolve() == args.stage.resolve()

    if in_place and not args.dry_run and not args.no_backup:
        bak = args.stage.with_suffix(args.stage.suffix + ".bak")
        if not bak.exists():
            shutil.copy2(args.stage, bak)
            print(f"[patch] backup → {bak}")
        else:
            print(f"[patch] backup already exists → {bak} (kept)")

    stage = Usd.Stage.Open(str(args.stage))
    if not stage:
        sys.exit(f"Failed to open stage: {args.stage}")

    if args.object_root:
        roots = [args.object_root]
    else:
        roots = find_object_roots(stage)
        if not roots:
            sys.exit(
                "ArticulationRoot를 못 찾음. --object-root로 직접 지정해주세요."
            )

    print(f"[patch] objects discovered: {roots}")
    for r in roots:
        patch_object(stage, r, args)

    patch_articulation_solvers(stage, args)

    if args.dry_run:
        print("[patch] DRY RUN — nothing written.")
    else:
        stage.GetRootLayer().Export(str(output))
        print(f"[patch] saved → {output}")


if __name__ == "__main__":
    main()
