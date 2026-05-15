# ABOUTME: Builds per-link Gaussian USDZ files and VHACD compound collision parts.
# ABOUTME: Produces Step2-ready collision parts without a hull-friendly proxy pass.
#!/usr/bin/env python3
"""
Step 1 VHACD: 링크별 Gaussian USDZ 생성 + compound convex collision parts 생성.

실행 환경:
  conda activate /mnt/users/inrol/.conda/envs/3dgrut

이 스크립트는 STL을 단일 convex hull로 크게 감싸지 않고, VHACD/convex
decomposition으로 여러 convex part를 만든다. Step2는 이 part들을 링크 아래
manual_collision/mesh_XXX 로 등록해서 하나의 compound collider처럼 사용한다.
"""

from __future__ import annotations

import argparse
import json
import shutil
import subprocess
import sys
import xml.etree.ElementTree as ET
from pathlib import Path


BASE_DIR = Path(__file__).resolve().parent
DEFAULT_DATA_ROOT = BASE_DIR / "issac_sim_urdf"


def parse_urdf(urdf_path: Path):
    tree = ET.parse(urdf_path)
    root = tree.getroot()

    links = {}
    for link_elem in root.findall("link"):
        name = link_elem.get("name")
        link_info = {"name": name, "visual_origin": None, "mesh_file": None, "collision_mesh_file": None}

        visual = link_elem.find("visual")
        if visual is not None:
            origin = visual.find("origin")
            if origin is not None:
                xyz = [float(v) for v in origin.get("xyz", "0 0 0").split()]
                rpy = [float(v) for v in origin.get("rpy", "0 0 0").split()]
                link_info["visual_origin"] = {"xyz": xyz, "rpy": rpy}
            geom = visual.find("geometry/mesh")
            if geom is not None:
                link_info["mesh_file"] = geom.get("filename")

        collision = link_elem.find("collision")
        if collision is not None:
            geom = collision.find("geometry/mesh")
            if geom is not None:
                link_info["collision_mesh_file"] = geom.get("filename")

        links[name] = link_info

    joints = {}
    for joint_elem in root.findall("joint"):
        name = joint_elem.get("name")
        jtype = joint_elem.get("type")
        parent = joint_elem.find("parent").get("link")
        child = joint_elem.find("child").get("link")

        origin = joint_elem.find("origin")
        xyz = [float(v) for v in origin.get("xyz", "0 0 0").split()]
        rpy = [float(v) for v in origin.get("rpy", "0 0 0").split()]

        axis_elem = joint_elem.find("axis")
        axis = [float(v) for v in axis_elem.get("xyz", "0 0 1").split()] if axis_elem is not None else [0, 0, 1]

        limit_elem = joint_elem.find("limit")
        limit = {}
        if limit_elem is not None:
            limit = {
                "lower": float(limit_elem.get("lower", "0")),
                "upper": float(limit_elem.get("upper", "0")),
                "effort": float(limit_elem.get("effort", "0")),
                "velocity": float(limit_elem.get("velocity", "0")),
            }

        joints[name] = {
            "name": name,
            "type": jtype,
            "parent": parent,
            "child": child,
            "origin_xyz": xyz,
            "origin_rpy": rpy,
            "axis": axis,
            "limit": limit,
        }

    return links, joints


def get_visual_links(links):
    return [name for name, info in links.items() if info["mesh_file"] is not None]


def build_link_gaussian_map(visual_link_names, gaussian_dir: Path):
    return {
        link_name: gaussian_dir / f"gaussian_{index}.ply"
        for index, link_name in enumerate(visual_link_names, start=1)
    }


def build_link_stl_map(links, urdf_dir: Path):
    mapping = {}
    for link_name, info in links.items():
        mesh_file = info.get("collision_mesh_file") or info.get("mesh_file")
        if mesh_file:
            mapping[link_name] = urdf_dir / mesh_file
    return mapping


def load_clean_mesh(stl_path: Path):
    import trimesh

    mesh = trimesh.load(str(stl_path), force="mesh")
    if isinstance(mesh, trimesh.Scene):
        geometries = [g for g in mesh.geometry.values() if isinstance(g, trimesh.Trimesh)]
        if not geometries:
            raise ValueError(f"no mesh geometry in scene: {stl_path}")
        mesh = trimesh.util.concatenate(geometries)
    if not isinstance(mesh, trimesh.Trimesh):
        raise ValueError(f"unsupported mesh type: {type(mesh)}")

    mesh.remove_unreferenced_vertices()
    mesh.merge_vertices()
    if hasattr(mesh, "remove_degenerate_faces"):
        mesh.remove_degenerate_faces()
    elif hasattr(mesh, "nondegenerate_faces"):
        mesh.update_faces(mesh.nondegenerate_faces())
    if hasattr(mesh, "remove_duplicate_faces"):
        mesh.remove_duplicate_faces()
    elif hasattr(mesh, "unique_faces"):
        mesh.update_faces(mesh.unique_faces())
    mesh.remove_unreferenced_vertices()
    return mesh


def convex_decompose(mesh, max_hulls: int, resolution: int):
    import trimesh

    try:
        from trimesh.decomposition import convex_decomposition
    except Exception as exc:
        raise RuntimeError(
            "trimesh.decomposition.convex_decomposition is unavailable. "
            "Install a VHACD backend such as vhacdx/pyVHACD in the 3dgrut env."
        ) from exc

    try:
        parts = convex_decomposition(
            mesh,
            maxConvexHulls=max_hulls,
            resolution=resolution,
        )
    except TypeError:
        parts = convex_decomposition(mesh)

    if not isinstance(parts, (list, tuple)):
        parts = [parts]

    meshes = []
    for part in parts:
        if isinstance(part, trimesh.Trimesh):
            part_mesh = part
        elif isinstance(part, dict) and "vertices" in part and "faces" in part:
            part_mesh = trimesh.Trimesh(
                vertices=part["vertices"],
                faces=part["faces"],
                process=False,
            )
        else:
            continue
        if len(part_mesh.vertices) > 0 and len(part_mesh.faces) > 0:
            meshes.append(part_mesh)
    return meshes


def write_vhacd_parts(link_name: str, stl_path: Path, gaussians_out_dir: Path, max_hulls: int, resolution: int):
    mesh = load_clean_mesh(stl_path)
    raw_ply = gaussians_out_dir / f"{link_name}_collision.ply"
    mesh.export(str(raw_ply), file_type="ply")

    parts_dir = gaussians_out_dir / f"{link_name}_collision_watertight_parts"
    if parts_dir.exists():
        for old in parts_dir.glob("*.ply"):
            old.unlink()
    parts_dir.mkdir(parents=True, exist_ok=True)

    parts = convex_decompose(mesh, max_hulls=max_hulls, resolution=resolution)
    if not parts:
        raise RuntimeError(f"VHACD produced no parts for {link_name}")

    part_paths = []
    for index, part in enumerate(parts):
        part.remove_unreferenced_vertices()
        part.merge_vertices()
        part_path = parts_dir / f"part_{index:03d}.ply"
        part.export(str(part_path), file_type="ply")
        part_paths.append(part_path)

    # Keep this filename populated for tooling that expects a single preview mesh.
    preview_path = gaussians_out_dir / f"{link_name}_collision_watertight.ply"
    if len(parts) == 1:
        shutil.copy2(part_paths[0], preview_path)
    else:
        import trimesh

        combined = trimesh.util.concatenate(parts)
        combined.export(str(preview_path), file_type="ply")

    return {
        "raw_ply": f"gaussians/{raw_ply.name}",
        "preview_ply": f"gaussians/{preview_path.name}",
        "parts_dir": f"gaussians/{parts_dir.name}",
        "part_count": len(part_paths),
        "input_faces": int(len(mesh.faces)),
        "part_faces": [int(len(part.faces)) for part in parts],
    }


def main():
    parser = argparse.ArgumentParser(description="Step 1: Gaussian USDZ + VHACD collision parts")
    parser.add_argument("--object_name", required=True,
                        help="Object name. Defaults --data_dir to <repo>/issac_sim_urdf/<name> and --output_dir to <repo>/<name>.")
    parser.add_argument("--data_dir", type=Path, default=None,
                        help="Override input data dir (default: <repo>/issac_sim_urdf/<object_name>)")
    parser.add_argument("--output_dir", type=Path, default=None,
                        help="Override output dir (default: <repo>/<object_name>)")
    parser.add_argument("--threedgrut_dir", type=Path, default=BASE_DIR / "3dgrut")
    parser.add_argument("--max_hulls", type=int, default=16)
    parser.add_argument("--resolution", type=int, default=100000)
    args = parser.parse_args()

    data_dir = (args.data_dir if args.data_dir is not None else DEFAULT_DATA_ROOT / args.object_name).resolve()
    output_dir = (args.output_dir if args.output_dir is not None else BASE_DIR / args.object_name).resolve()
    threedgrut_dir = args.threedgrut_dir

    urdf_path = data_dir / "urdf" / "object.urdf"
    gaussian_dir = data_dir / "gaussian"
    urdf_dir = data_dir / "urdf"

    if not urdf_path.exists():
        raise SystemExit(f"ERROR: URDF 파일 없음: {urdf_path}")
    if not gaussian_dir.exists():
        raise SystemExit(f"ERROR: 가우시안 디렉토리 없음: {gaussian_dir}")

    output_dir.mkdir(parents=True, exist_ok=True)
    gaussians_out_dir = output_dir / "gaussians"
    gaussians_out_dir.mkdir(exist_ok=True)

    print("=" * 60)
    print("Step 1 VHACD: Gaussian USDZ + compound convex collision parts")
    print(f"  데이터: {data_dir}")
    print(f"  출력:   {output_dir}")
    print(f"  VHACD:  max_hulls={args.max_hulls}, resolution={args.resolution}")
    print("=" * 60)

    links, joints = parse_urdf(urdf_path)
    visual_link_names = get_visual_links(links)
    link_gaussian_map = build_link_gaussian_map(visual_link_names, gaussian_dir)
    link_stl_map = build_link_stl_map(links, urdf_dir)

    link_usdz_map = {}
    collision_info = {}

    print("\n[1/4] Gaussian PLY -> USDZ")
    for link_name, ply_path in link_gaussian_map.items():
        usdz_path = gaussians_out_dir / f"{link_name}.usdz"
        final_usdz = gaussians_out_dir / f"{link_name}_final.usdz"

        if not ply_path.exists():
            print(f"  SKIP: {link_name} gaussian 없음: {ply_path}")
            continue

        cmd = [
            sys.executable,
            "-m",
            "threedgrut.export.scripts.ply_to_usd",
            str(ply_path),
            "--output_file",
            str(usdz_path),
        ]
        result = subprocess.run(cmd, cwd=str(threedgrut_dir), capture_output=True, text=True)
        if result.returncode != 0:
            print(f"  ERROR {link_name}: {result.stderr[:800]}")
            continue
        shutil.copy2(usdz_path, final_usdz)
        link_usdz_map[link_name] = f"gaussians/{final_usdz.name}"
        print(f"  OK: {link_name} -> {final_usdz.name}")

    print("\n[2/4] STL -> VHACD collision parts")
    for link_name in link_usdz_map:
        stl_path = link_stl_map.get(link_name)
        if stl_path is None or not stl_path.exists():
            print(f"  SKIP: {link_name} STL 없음")
            continue
        info = write_vhacd_parts(
            link_name,
            stl_path,
            gaussians_out_dir,
            max_hulls=args.max_hulls,
            resolution=args.resolution,
        )
        collision_info[link_name] = info
        print(
            f"  OK: {link_name} parts={info['part_count']} "
            f"input_faces={info['input_faces']} part_faces={info['part_faces']}"
        )

    print("\n[3/4] URDF/mesh 복사")
    output_urdf_dir = output_dir / "urdf"
    output_urdf_dir.mkdir(exist_ok=True)
    urdf_dst = output_urdf_dir / "object.urdf"
    if urdf_path.resolve() != urdf_dst.resolve():
        shutil.copy2(urdf_path, urdf_dst)
    meshes_src = urdf_dir / "meshes"
    if meshes_src.exists():
        meshes_dst = output_urdf_dir / "meshes"
        meshes_dst.mkdir(exist_ok=True)
        for mesh_file in meshes_src.iterdir():
            if mesh_file.is_file():
                dst = meshes_dst / mesh_file.name
                if mesh_file.resolve() != dst.resolve():
                    shutil.copy2(mesh_file, dst)

    print("\n[4/4] pipeline_info.json 저장")
    output_info = {
        "links": links,
        "joints": joints,
        "visual_link_names": visual_link_names,
        "link_usdz_map": link_usdz_map,
        "collision_mode": "vhacd_compound_convex",
        "collision_info": collision_info,
    }
    with open(output_dir / "pipeline_info.json", "w", encoding="utf-8") as f:
        json.dump(output_info, f, indent=2, ensure_ascii=False)
    print(f"  pipeline_info.json 저장 완료: {output_dir / 'pipeline_info.json'}")
    print("\n다음 단계:")
    print(f"  python {BASE_DIR / 'pipeline_step2_isaacsim_physics_ready.py'} --object_name {args.object_name} --free_base")


if __name__ == "__main__":
    main()
