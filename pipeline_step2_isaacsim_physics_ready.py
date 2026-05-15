#!/usr/bin/env python3
"""
Step 2 (VHACD): Isaac Sim physics-ready Gaussian articulated object 스폰.

VHACD 가 정식 collision path 다. Step1 이 만든 link 별 convex part PLY 만 최종
collider 로 author 하며, 활성 collision prim 경로는 `/<link>/vhacd_collision/part_XXX`
하나로 통일된다. 옛 STL 단일-mesh 경로(`collision_v2`) 와 monkeypatch wrapper 는
제거되었다.

실행 환경: conda activate /mnt/users/inrol/conda_envs/isaac-sim51

전제 조건: Step1 (`pipeline_step1_prepare_physics_ready_vhacd.py`) 결과로
`<output_dir>/pipeline_info.json` 과 link 별 `gaussians/<link>_collision_watertight_parts/part_*.ply`
가 존재해야 한다.

흐름:
1. pipeline_info.json 검증 (collision_mode == 'vhacd_compound_convex' 및 part PLY 존재)
2. 장면 셋업 (PhysicsScene, GroundPlane, lights)
3. URDF sanitize 후 importer 로 articulation 생성
4. URDF importer 가 만든 `/colliders` 자동 collider 비활성화
5. 각 link 에 Gaussian USDZ 시각 부착 + VHACD part PLY 들을 convexHull collider 로 등록
6. USD export
"""

import argparse
import json
import sys
from pathlib import Path

# ============================================================
# 설정
# ============================================================
BASE_DIR = Path(__file__).resolve().parent

# ── 기본 동작 ──
# 실제 배포형 파이프라인에서는 collision mesh를 보이지 않게 유지한다.
DEFAULT_SHOW_COLLISION = False

# 디버그 색상 (R, G, B) 0~1
COLLISION_COLOR_PALETTE = [
    (1.0, 0.2, 0.2),  # 빨강 - link_1
    (0.2, 1.0, 0.2),  # 초록 - link_2
    (0.2, 0.4, 1.0),  # 파랑 - link_3
    (1.0, 1.0, 0.2),  # 노랑 - link_4
    (1.0, 0.2, 1.0),  # 마젠타 - link_5
    (0.2, 1.0, 1.0),  # 시안 - link_6
]
JOINT_DEBUG_COLOR = (1.0, 0.5, 0.0)  # 주황 - joint marker
JOINT_MARKER_RADIUS = 0.02  # joint 표시 구의 반지름 (m, URDF 단위에 맞춰 조정)


def parse_args():
    parser = argparse.ArgumentParser(description="Step 2 (VHACD): Isaac Sim 가우시안 관절 객체 생성")
    parser.add_argument(
        "--object_name",
        default=None,
        help="객체 이름. 지정 시 --output_dir 기본값을 <repo>/<object_name> 으로 설정.",
    )
    parser.add_argument(
        "--output_dir",
        type=Path,
        default=None,
        help="Step1 출력 디렉토리 (pipeline_info.json 포함). 기본: <repo>/<object_name>",
    )
    parser.add_argument(
        "--headless",
        action="store_true",
        help="헤드리스 모드 (화면 없이 실행)",
    )
    parser.add_argument(
        "--show_collision",
        action="store_true",
        help="collision mesh를 색상으로 보이게 표시",
    )
    parser.add_argument(
        "--free_base",
        action="store_true",
        help="URDF를 movable/free-base articulation으로 임포트",
    )
    parser.add_argument(
        "--exit_after_export",
        action="store_true",
        help="USD 저장 직후 종료 (headless 배치용)",
    )
    parser.add_argument(
        "--mass_scale",
        type=float,
        default=1.0,
        help="URDF 질량/관성 스케일 배수 (예: 0.03)",
    )
    parsed = parser.parse_args()
    if parsed.output_dir is None:
        if not parsed.object_name:
            parser.error("--object_name 또는 --output_dir 둘 중 하나는 반드시 지정해야 합니다.")
        parsed.output_dir = BASE_DIR / parsed.object_name
    # USDZ reference 의 assetPath 가 절대경로로 박히도록 강제. 상대경로면 stage.Export
    # 이후 resolve 가 깨져서 가우시안 Volume filePath 가 잘못된 곳을 가리킨다.
    parsed.output_dir = parsed.output_dir.resolve()
    return parsed


# 인자를 먼저 파싱 (SimulationApp 전에)
args = parse_args()
output_dir = args.output_dir
DEBUG_COLORS = args.show_collision or DEFAULT_SHOW_COLLISION

# ============================================================
# 파이프라인 정보 로드
# ============================================================
pipeline_info_path = output_dir / "pipeline_info.json"
if not pipeline_info_path.exists():
    print(f"ERROR: pipeline_info.json 없음: {pipeline_info_path}")
    print("먼저 pipeline_step1_prepare_physics_ready_vhacd.py를 실행하세요.")
    sys.exit(1)

with open(pipeline_info_path) as f:
    pipeline_info = json.load(f)

# VHACD 산출물 검증: collision_mode 와 link 별 part PLY 가 모두 있어야 한다.
_collision_mode = pipeline_info.get("collision_mode")
if _collision_mode != "vhacd_compound_convex":
    print(
        f"WARNING: collision_mode 가 'vhacd_compound_convex' 가 아닙니다 (현재: {_collision_mode!r}). "
        "Step1 을 VHACD 모드로 다시 돌렸는지 확인하세요."
    )
_missing_parts = []
for _link_name in pipeline_info.get("visual_link_names", []):
    _parts_dir = output_dir / "gaussians" / f"{_link_name}_collision_watertight_parts"
    if not _parts_dir.exists() or not list(_parts_dir.glob("part_*.ply")):
        _missing_parts.append(str(_parts_dir))
if _missing_parts:
    print("ERROR: VHACD collision part 가 없는 링크가 있습니다:")
    for _p in _missing_parts:
        print(f"  - {_p}")
    sys.exit(1)

links = pipeline_info["links"]
joints = pipeline_info["joints"]
visual_link_names = pipeline_info["visual_link_names"]
# USDZ 경로 해석: 상대경로면 output_dir 기준, 절대경로면 그대로 사용
link_usdz_map = {}
for k, v in pipeline_info["link_usdz_map"].items():
    p = Path(v)
    if p.is_absolute() and p.exists():
        link_usdz_map[k] = p
    elif p.is_absolute():
        # 절대경로인데 존재하지 않으면 output_dir 기준으로 재탐색
        link_usdz_map[k] = output_dir / "gaussians" / p.name
    else:
        # 상대경로 → output_dir 기준
        link_usdz_map[k] = output_dir / v

urdf_path = output_dir / "urdf" / "object.urdf"

print("=" * 60)
print("Step 2 (VHACD): Isaac Sim Gaussian 객체 + VHACD compound collision 스폰")
print(f"  output_dir: {output_dir}")
print(f"  Visual 링크: {len(visual_link_names)}개 {visual_link_names}")
print(f"  조인트: {len(joints)}개")
print(f"  USDZ 매핑: {len(link_usdz_map)}개")
print(f"  Base 모드: {'free/movable' if args.free_base else 'fixed/static'}")
print(f"  질량 스케일: {args.mass_scale}")
print("=" * 60)

# ============================================================
# Isaac Sim 초기화 (반드시 다른 import 전에 실행)
# ============================================================
print("\nIsaac Sim 초기화 중...")
from isaacsim import SimulationApp

CONFIG = {
    "headless": args.headless,
    "width": 1280,
    "height": 720,
    "renderer": "RayTracedLighting",
}
simulation_app = SimulationApp(CONFIG)

# Isaac Sim이 시작된 후에 나머지 모듈 import
import omni.kit.commands
import omni.usd
from pxr import Gf, Sdf, Usd, UsdGeom, UsdLux, UsdPhysics

VHACD_COLLISION_APPROXIMATION = "convexHull"


def setup_scene(stage):
    """기본 장면 설정: 조명, 바닥, 물리"""
    # Physics Scene
    physics_scene_path = "/World/PhysicsScene"
    physics_scene = UsdPhysics.Scene.Define(stage, physics_scene_path)
    physics_scene.CreateGravityDirectionAttr(Gf.Vec3f(0, 0, -1))
    physics_scene.CreateGravityMagnitudeAttr(9.81)

    # Ground plane
    ground_path = "/World/GroundPlane"
    UsdGeom.Xform.Define(stage, ground_path)
    ground_mesh = UsdGeom.Mesh.Define(stage, ground_path + "/mesh")
    ground_mesh.CreatePointsAttr([(-500, -500, 0), (500, -500, 0), (500, 500, 0), (-500, 500, 0)])
    ground_mesh.CreateFaceVertexCountsAttr([4])
    ground_mesh.CreateFaceVertexIndicesAttr([0, 1, 2, 3])
    UsdPhysics.CollisionAPI.Apply(ground_mesh.GetPrim())

    # Dome Light
    dome_light = UsdLux.DomeLight.Define(stage, "/World/DomeLight")
    dome_light.CreateIntensityAttr(1000)

    # Distant Light
    dist_light = UsdLux.DistantLight.Define(stage, "/World/DistantLight")
    dist_light.CreateIntensityAttr(3000)
    xform = UsdGeom.Xformable(dist_light.GetPrim())
    xform.AddRotateXYZOp().Set(Gf.Vec3f(-45, 45, 0))

    print("  장면 설정 완료 (물리, 조명, 바닥)")


def sanitize_urdf(urdf_path, mass_scale=1.0):
    """
    Isaac Sim 호환되도록 URDF를 자동 보정. 원본은 유지하고 _fixed.urdf 를 생성.

    보정 사항:
    - floating joint → fixed joint (Isaac Sim 미지원)
    - base→link_1 이 revolute 인데 axis/limit 없으면 → fixed 로 변환
    - base 링크의 mass=0 → 최소값(0.001) 부여
    - revolute joint 에 axis 없으면 기본 axis 추가
    """
    import xml.etree.ElementTree as ET

    tree = ET.parse(urdf_path)
    root = tree.getroot()
    modified = False

    link_names = [link_elem.get("name") for link_elem in root.findall("link")]

    for joint_elem in root.findall("joint"):
        jname = joint_elem.get("name")
        jtype = joint_elem.get("type")

        # floating → fixed
        if jtype == "floating":
            joint_elem.set("type", "fixed")
            print(f"  [URDF FIX] joint '{jname}': floating → fixed")
            modified = True

        # revolute 인데 axis 나 limit 이 없으면 fixed 로 변환
        if jtype == "revolute":
            axis_elem = joint_elem.find("axis")
            limit_elem = joint_elem.find("limit")
            if axis_elem is None and limit_elem is None:
                joint_elem.set("type", "fixed")
                print(f"  [URDF FIX] joint '{jname}': revolute (no axis/limit) → fixed")
                modified = True
            elif axis_elem is None:
                # limit 은 있지만 axis 없으면 기본 axis 추가
                axis_elem = ET.SubElement(joint_elem, "axis")
                axis_elem.set("xyz", "0 0 1")
                print(f"  [URDF FIX] joint '{jname}': 기본 axis (0 0 1) 추가")
                modified = True

    # base 링크 mass=0 → 최소값
    for link_elem in root.findall("link"):
        if link_elem.get("name") == "base":
            inertial = link_elem.find("inertial")
            if inertial is not None:
                mass_elem = inertial.find("mass")
                if mass_elem is not None and float(mass_elem.get("value", "0")) <= 0:
                    mass_elem.set("value", "0.001")
                    inertia_elem = inertial.find("inertia")
                    if inertia_elem is not None:
                        for attr in ["ixx", "iyy", "izz"]:
                            if float(inertia_elem.get(attr, "0")) <= 0:
                                inertia_elem.set(attr, "0.000001")
                    print(f"  [URDF FIX] base: mass=0 → 0.001, inertia 최소값 보정")
                    modified = True

        inertial = link_elem.find("inertial")
        if inertial is not None:
            inertia_elem = inertial.find("inertia")
            if inertia_elem is not None:
                fixed_attrs = []
                for attr in ["ixx", "iyy", "izz"]:
                    value = float(inertia_elem.get(attr, "0"))
                    if value <= 0:
                        inertia_elem.set(attr, str(max(abs(value), 0.000001)))
                        fixed_attrs.append(attr)
                if fixed_attrs:
                    print(f"  [URDF FIX] link '{link_elem.get('name')}': inertia {fixed_attrs} 양수로 보정")
                    modified = True

    if abs(mass_scale - 1.0) > 1e-9:
        for link_elem in root.findall("link"):
            inertial = link_elem.find("inertial")
            if inertial is None:
                continue

            mass_elem = inertial.find("mass")
            if mass_elem is not None:
                original_mass = float(mass_elem.get("value", "0"))
                min_mass = 0.001 if link_elem.get("name") == "base" else 0.0001
                scaled_mass = max(original_mass * mass_scale, min_mass)
                mass_elem.set("value", f"{scaled_mass:.9g}")

            inertia_elem = inertial.find("inertia")
            if inertia_elem is not None:
                for attr in ["ixx", "ixy", "ixz", "iyy", "iyz", "izz"]:
                    original = float(inertia_elem.get(attr, "0"))
                    inertia_elem.set(attr, f"{original * mass_scale:.9g}")

        print(f"  [URDF FIX] 모든 link 질량/관성에 mass_scale={mass_scale} 적용")
        modified = True

    # URDF importer는 base와 연결되지 않은 link subtree를 제대로 가져오지 못할 수 있다.
    # base가 있고 첫 visual link가 어떤 joint의 child도 아니면 base에 fixed joint로 연결한다.
    if "base" in link_names:
        child_links = {
            joint_elem.find("child").get("link")
            for joint_elem in root.findall("joint")
            if joint_elem.find("child") is not None
        }
        has_base_child = any(
            joint_elem.find("parent") is not None
            and joint_elem.find("parent").get("link") == "base"
            for joint_elem in root.findall("joint")
        )
        if not has_base_child:
            root_visual_links = []
            for link_elem in root.findall("link"):
                lname = link_elem.get("name")
                if lname == "base" or lname in child_links:
                    continue
                if link_elem.find("visual/geometry/mesh") is not None:
                    root_visual_links.append(lname)

            if root_visual_links:
                child = root_visual_links[0]
                joint_name = f"base_to_{child}"
                joint_elem = ET.SubElement(root, "joint")
                joint_elem.set("name", joint_name)
                joint_elem.set("type", "fixed")
                parent_elem = ET.SubElement(joint_elem, "parent")
                parent_elem.set("link", "base")
                child_elem = ET.SubElement(joint_elem, "child")
                child_elem.set("link", child)
                origin_elem = ET.SubElement(joint_elem, "origin")
                origin_elem.set("xyz", "0 0 0")
                origin_elem.set("rpy", "0 0 0")
                print(f"  [URDF FIX] disconnected root '{child}'를 base에 fixed joint로 연결: {joint_name}")
                modified = True

    if modified:
        fixed_path = urdf_path.parent / (urdf_path.stem + "_fixed.urdf")
        tree.write(str(fixed_path), xml_declaration=True, encoding="utf-8")
        print(f"  [URDF FIX] 보정된 URDF 저장: {fixed_path.name}")
        return fixed_path
    else:
        print(f"  [URDF] 보정 불필요")
        return urdf_path


def import_urdf_articulation(stage, urdf_path, free_base=False, mass_scale=1.0):
    """URDF를 Isaac Sim에 임포트하여 Articulation 생성."""
    # URDF 보정
    urdf_path = sanitize_urdf(urdf_path, mass_scale=mass_scale)

    manager = omni.kit.app.get_app().get_extension_manager()
    manager.set_extension_enabled_immediate("isaacsim.asset.importer.urdf", True)

    for _ in range(10):
        simulation_app.update()

    from isaacsim.asset.importer.urdf import _urdf

    import_config = _urdf.ImportConfig()
    import_config.merge_fixed_joints = False
    import_config.fix_base = not free_base
    import_config.import_inertia_tensor = True
    import_config.make_default_prim = False
    import_config.create_physics_scene = False
    # 실제 물리 충돌은 URDF collision mesh를 Isaac importer가 convex decomposition
    # collider로 변환한 것을 사용한다. Gaussian USDZ 내부 triangle collision은
    # attach 단계에서 제거한다.
    try:
        import_config.collision_from_visuals = False
        import_config.convex_decomp = True
        import_config.set_self_collision(False)
        print(
            "  URDF collision 설정: "
            "collision_from_visuals=False, convex_decomp=True, self_collision=False"
        )
    except Exception as exc:
        print(f"  WARN: URDF collision 설정 일부 적용 실패: {exc}")
    print(f"  URDF base 설정: fix_base={import_config.fix_base}")

    # drive type: Isaac Sim 5.1은 enum을 요구
    try:
        import_config.default_drive_type = _urdf.UrdfJointTargetType.JOINT_DRIVE_POSITION
    except AttributeError:
        try:
            import_config.default_drive_type = _urdf.UrdfJointTargetType(1)
        except Exception:
            pass  # 기본값 사용

    try:
        import_config.default_drive_strength = 1000.0
        import_config.default_position_drive_damping = 100.0
    except Exception:
        pass  # 해당 속성이 없으면 기본값 사용

    urdf_interface = _urdf.acquire_urdf_interface()
    urdf_dir = str(urdf_path.parent)
    urdf_file = urdf_path.name

    parsed_robot = urdf_interface.parse_urdf(urdf_dir, urdf_file, import_config)
    print(f"  URDF 파싱 완료: {urdf_file}")

    robot_path = urdf_interface.import_robot(
        urdf_dir, urdf_file, parsed_robot, import_config, "", False
    )
    print(f"  로봇 임포트 완료: {robot_path}")

    for _ in range(5):
        simulation_app.update()

    return robot_path


def _find_link_prim(robot_prim, link_name):
    """robot 하위에서 link_name 에 해당하는 prim 찾기 (이름 변형 매칭 포함)"""
    exact = None
    fuzzy = None
    target_norm = link_name.replace("_", "").lower()
    for prim in Usd.PrimRange(robot_prim):
        pname = prim.GetName()
        if pname == link_name:
            exact = prim
            break
        if pname.replace("_", "").lower() == target_norm:
            fuzzy = prim
    return exact or fuzzy


def _classify_child_prims(link_prim):
    """
    link prim 하위에서 visual / collision mesh prim들을 분류.
    URDF importer는 보통 'visuals' / 'collisions' 라는 서브 Xform 아래에 mesh를 둡니다.
    """
    visuals = []
    collisions = []
    for child in Usd.PrimRange(link_prim):
        if not child.IsA(UsdGeom.Mesh):
            continue
        path_str = str(child.GetPath()).lower()
        if "collision" in path_str:
            collisions.append(child)
        elif "visual" in path_str:
            visuals.append(child)
        else:
            # 분류 불가 → visual 로 간주
            visuals.append(child)
    return visuals, collisions


def _set_display_color(mesh_prim, rgb):
    """
    mesh prim 에 displayColor 설정.
    interpolation='constant' 로 설정해야 단일 색상이 전체에 균일하게 적용됨.
    """
    mesh = UsdGeom.Mesh(mesh_prim)
    color_attr = mesh.GetDisplayColorAttr()
    if not color_attr:
        color_attr = mesh.CreateDisplayColorAttr()
    color_attr.Set([Gf.Vec3f(*rgb)])
    # interpolation 명시 (안 하면 vertex 단위로 보간 시도해서 색이 안 보일 수 있음)
    primvar = UsdGeom.PrimvarsAPI(mesh).GetPrimvar("displayColor")
    if primvar:
        primvar.SetInterpolation(UsdGeom.Tokens.constant)


def _force_collision_visible(mesh_prim):
    """
    URDF importer 가 collision 메시에 설정한 purpose='guide' 를 'default' 로 변경하여
    뷰포트에서 보이도록 만든다. 추가로 visibility 도 inherited 로 설정.
    """
    imageable = UsdGeom.Imageable(mesh_prim)
    # purpose 를 default 로 강제 (guide / proxy 면 일반 뷰포트에서 안 보임)
    purpose_attr = imageable.GetPurposeAttr()
    if purpose_attr:
        purpose_attr.Set(UsdGeom.Tokens.default_)
    else:
        imageable.CreatePurposeAttr(UsdGeom.Tokens.default_)
    # 부모 체인 visibility 도 inherit 로
    vis_attr = imageable.GetVisibilityAttr()
    if vis_attr:
        vis_attr.Set(UsdGeom.Tokens.inherited)
    imageable.MakeVisible()

    # 부모 (보통 'collisions' Xform) 의 purpose 도 default 로
    parent = mesh_prim.GetParent()
    if parent and parent.IsValid():
        parent_imageable = UsdGeom.Imageable(parent)
        if parent_imageable:
            p_attr = parent_imageable.GetPurposeAttr()
            if p_attr:
                p_attr.Set(UsdGeom.Tokens.default_)
            else:
                parent_imageable.CreatePurposeAttr(UsdGeom.Tokens.default_)
            pv = parent_imageable.GetVisibilityAttr()
            if pv:
                pv.Set(UsdGeom.Tokens.inherited)


def _disable_collisions_under(stage, root_path):
    """
    root_path 하위 모든 prim 에서 UsdPhysics.CollisionAPI 와
    UsdPhysics.MeshCollisionAPI 를 완전 제거.
    가우시안 USDZ 내부의 충돌 메시가 dynamic body 에러를 일으키는 것을 방지.

    단순히 collisionEnabled=False 만으로는 PhysX parser 가 여전히 읽으므로,
    API schema 자체를 RemoveAPI 로 제거한다.
    """
    # 레퍼런스가 resolve 되도록 한 프레임 대기
    simulation_app.update()

    root_prim = stage.GetPrimAtPath(root_path)
    if not root_prim:
        return
    count = 0
    for prim in Usd.PrimRange(root_prim):
        removed = False
        # CollisionAPI 완전 제거
        if prim.HasAPI(UsdPhysics.CollisionAPI):
            prim.RemoveAPI(UsdPhysics.CollisionAPI)
            removed = True
        # MeshCollisionAPI 완전 제거
        try:
            if prim.HasAPI(UsdPhysics.MeshCollisionAPI):
                prim.RemoveAPI(UsdPhysics.MeshCollisionAPI)
                removed = True
        except Exception:
            pass
        # 혹시 남아있으면 속성 레벨에서도 비활성
        collision_attr = prim.GetAttribute("physics:collisionEnabled")
        if collision_attr and collision_attr.IsValid():
            collision_attr.Set(False)
            removed = True
        if removed:
            count += 1
    if count > 0:
        print(f"    [FIX] gaussian_visual 하위 collision 제거: {count}개 prim")


def _disable_collision_prim(prim):
    """기존 URDF collision prim을 비활성화하여 manual collision만 사용하게 한다."""
    if not prim or not prim.IsValid():
        return
    try:
        collision_api = UsdPhysics.CollisionAPI.Apply(prim)
        collision_api.CreateCollisionEnabledAttr(False).Set(False)
    except Exception:
        attr = prim.GetAttribute("physics:collisionEnabled")
        if attr and attr.IsValid():
            attr.Set(False)
    UsdGeom.Imageable(prim).MakeInvisible()


def _apply_origin_xform(xformable, origin):
    """URDF origin(xyz/rpy)을 USD Xform op로 적용."""
    xyz = origin.get("xyz", [0, 0, 0]) if origin else [0, 0, 0]
    rpy = origin.get("rpy", [0, 0, 0]) if origin else [0, 0, 0]

    if any(abs(v) > 1e-9 for v in xyz):
        xformable.AddTranslateOp().Set(Gf.Vec3d(*xyz))
    if any(abs(v) > 1e-9 for v in rpy):
        import math

        rx, ry, rz = (math.degrees(v) for v in rpy)
        xformable.AddRotateXYZOp().Set(Gf.Vec3f(rx, ry, rz))


def _configure_convex_collision(mesh_prim, approximation=VHACD_COLLISION_APPROXIMATION):
    """VHACD part triangle mesh 를 convex hull collider 로 설정."""
    collision_api = UsdPhysics.CollisionAPI.Apply(mesh_prim)
    try:
        collision_api.CreateCollisionEnabledAttr(True).Set(True)
    except Exception:
        mesh_prim.CreateAttribute("physics:collisionEnabled", Sdf.ValueTypeNames.Bool, False).Set(True)

    mesh_collision_api = UsdPhysics.MeshCollisionAPI.Apply(mesh_prim)
    mesh_collision_api.CreateApproximationAttr().Set(approximation)

    try:
        from pxr import PhysxSchema

        physx_collision_api = PhysxSchema.PhysxCollisionAPI.Apply(mesh_prim)
        physx_collision_api.CreateContactOffsetAttr(0.04).Set(0.04)
        physx_collision_api.CreateRestOffsetAttr(0.0).Set(0.0)
    except Exception:
        pass


def create_vhacd_collision_meshes(stage, link_prim, link_name, links_info, debug=False, color=None):
    """
    Step1 이 만든 VHACD convex part PLY 들을 link 의 활성 collider 로 등록한다.
    활성 collision 경로는 `/<link>/vhacd_collision/part_XXX` 하나로 통일된다.
    """
    parts_dir = output_dir / "gaussians" / f"{link_name}_collision_watertight_parts"
    part_paths = sorted(parts_dir.glob("part_*.ply")) if parts_dir.exists() else []
    if not part_paths:
        raise RuntimeError(f"[VHACD] {link_name}: collision part 없음: {parts_dir}")

    try:
        import trimesh
        tri_meshes = [trimesh.load(str(path), force="mesh") for path in part_paths]
    except Exception as exc:
        raise RuntimeError(f"[VHACD] {link_name}: collision part 로드 실패: {exc}") from exc

    tri_meshes = [
        mesh for mesh in tri_meshes
        if not getattr(mesh, "is_empty", True)
        and len(getattr(mesh, "vertices", [])) > 0
        and len(getattr(mesh, "faces", [])) > 0
    ]
    if not tri_meshes:
        raise RuntimeError(f"[VHACD] {link_name}: 유효한 collision part 가 없음")

    link_path = str(link_prim.GetPath())
    col_xform = UsdGeom.Xform.Define(stage, f"{link_path}/vhacd_collision")
    origin = (links_info.get(link_name, {}) or {}).get("visual_origin") or {"xyz": [0, 0, 0], "rpy": [0, 0, 0]}
    _apply_origin_xform(col_xform, origin)

    authored_prims = []
    display_color = color or COLLISION_COLOR_PALETTE[0]
    for idx, tri_mesh in enumerate(tri_meshes):
        mesh = UsdGeom.Mesh.Define(stage, f"{link_path}/vhacd_collision/part_{idx:03d}")
        vertices = tri_mesh.vertices
        faces = tri_mesh.faces
        mesh.CreatePointsAttr([Gf.Vec3f(float(x), float(y), float(z)) for x, y, z in vertices])
        mesh.CreateFaceVertexCountsAttr([3] * len(faces))
        mesh.CreateFaceVertexIndicesAttr([int(i) for face in faces for i in face])
        min_v = vertices.min(axis=0)
        max_v = vertices.max(axis=0)
        mesh.CreateExtentAttr([
            Gf.Vec3f(float(min_v[0]), float(min_v[1]), float(min_v[2])),
            Gf.Vec3f(float(max_v[0]), float(max_v[1]), float(max_v[2])),
        ])

        _configure_convex_collision(mesh.GetPrim(), approximation=VHACD_COLLISION_APPROXIMATION)

        imageable = UsdGeom.Imageable(mesh.GetPrim())
        imageable.CreatePurposeAttr(UsdGeom.Tokens.default_).Set(UsdGeom.Tokens.default_)
        if debug:
            _force_collision_visible(mesh.GetPrim())
            _set_display_color(mesh.GetPrim(), display_color)
        else:
            imageable.MakeInvisible()
        authored_prims.append(mesh.GetPrim())

    print(f"    [VHACD] {link_name}: vhacd_collision parts={len(authored_prims)}, approx=convexHull")
    return authored_prims


def attach_gaussian_usdz_to_links(stage, robot_path, link_usdz_map, links_info, debug=False):
    """
    각 링크의 visual mesh를 가우시안 USDZ 레퍼런스로 교체.

    핵심:
    - 가우시안 USDZ 는 URDF 의 visual_origin 만큼 변환되어야 collision/visual 과 정확히 일치.
      (URDF importer 가 STL visual 에는 visual_origin 을 자동 적용하므로,
       가우시안에도 동일한 변환을 적용해야 정렬됨)
    - 일반 모드: 기존 STL visual 은 invisible / collision 은 그대로 (보이지 않음)
    - 디버그 모드: collision mesh 를 visible + 색상 표시
    """
    robot_prim = stage.GetPrimAtPath(robot_path)
    if not robot_prim:
        print(f"  ERROR: Robot prim not found at {robot_path}")
        return

    attached_count = 0
    link_idx = 0

    for link_name, usdz_path in link_usdz_map.items():
        if not usdz_path.exists():
            print(f"  SKIP: {usdz_path.name} 없음")
            continue

        link_prim = _find_link_prim(robot_prim, link_name)
        if not link_prim:
            print(f"  WARNING: Link prim '{link_name}' not found")
            continue

        link_prim_path = str(link_prim.GetPath())
        print(f"  링크 '{link_name}' ({link_prim_path})")

        # 1) visual / collision mesh 분류
        visuals, collisions = _classify_child_prims(link_prim)
        print(f"    visual mesh: {len(visuals)}개 / collision mesh: {len(collisions)}개")

        # 2) URDF 의 visual_origin 추출 (가우시안 정렬용)
        link_info = links_info.get(link_name, {})
        visual_origin = link_info.get("visual_origin") or {"xyz": [0, 0, 0], "rpy": [0, 0, 0]}
        vo_xyz = visual_origin["xyz"]
        vo_rpy = visual_origin["rpy"]

        # 3) 기존 STL visual 처리
        if debug:
            # 디버그: visual 은 invisible (가우시안과 겹치니 숨김)
            for v in visuals:
                UsdGeom.Imageable(v).MakeInvisible()
        else:
            for v in visuals:
                UsdGeom.Imageable(v).MakeInvisible()

        # 4) URDF importer collision 완전 제거 후 Step1 VHACD part 만 활성 collider 로 등록
        color = COLLISION_COLOR_PALETTE[link_idx % len(COLLISION_COLOR_PALETTE)]
        for c in collisions:
            if c.HasAPI(UsdPhysics.CollisionAPI):
                c.RemoveAPI(UsdPhysics.CollisionAPI)
            try:
                if c.HasAPI(UsdPhysics.MeshCollisionAPI):
                    c.RemoveAPI(UsdPhysics.MeshCollisionAPI)
            except Exception:
                pass
            UsdGeom.Imageable(c).MakeInvisible()

        create_vhacd_collision_meshes(stage, link_prim, link_name, links_info, debug=debug, color=color)

        # 5) 가우시안 USDZ 부착 (visual_origin 변환 적용)
        gs_xform_path = f"{link_prim_path}/gaussian_visual"
        gs_xform = UsdGeom.Xform.Define(stage, gs_xform_path)

        # visual_origin 만큼 translate / rotate 적용 → collision/visual 과 정렬
        if any(abs(v) > 1e-9 for v in vo_xyz):
            gs_xform.AddTranslateOp().Set(Gf.Vec3d(*vo_xyz))
        if any(abs(v) > 1e-9 for v in vo_rpy):
            import math
            rx, ry, rz = (math.degrees(v) for v in vo_rpy)
            gs_xform.AddRotateXYZOp().Set(Gf.Vec3f(rx, ry, rz))

        gs_xform.GetPrim().GetReferences().AddReference(assetPath=str(usdz_path))
        print(f"    gaussian_visual @ visual_origin xyz={vo_xyz}, rpy={vo_rpy}")

        # 6) 가우시안 USDZ 내부의 collision 비활성화
        #    Step1 에서 add_mesh_to_usdz --set_collision 으로 삽입된 collision mesh 가
        #    dynamic body 위에 triangle mesh 로 붙으면 PhysX 에러 발생.
        #    충돌은 URDF importer 가 만든 collisions/ 하위 mesh 가 담당하므로,
        #    gaussian_visual 하위의 모든 collision 을 제거한다.
        _disable_collisions_under(stage, gs_xform_path)

        attached_count += 1
        link_idx += 1

    stage.Save()
    print(f"  가우시안 부착 완료: {attached_count}/{len(link_usdz_map)}개 링크")


def add_joint_debug_markers(stage, robot_path, joints_info, links_info, debug=False):
    """
    디버그 모드일 때 각 joint 의 origin 위치에 색상 sphere 마커를 추가.
    joint origin 은 child link 의 부모 frame 에서의 위치이므로,
    parent link prim 아래에 sphere 를 생성하면 됨.
    """
    if not debug:
        return

    robot_prim = stage.GetPrimAtPath(robot_path)
    if not robot_prim:
        return

    print(f"  [DEBUG] joint 마커 생성 ({len(joints_info)}개)...")
    for jname, jinfo in joints_info.items():
        parent_link = jinfo["parent"]
        origin_xyz = jinfo["origin_xyz"]

        parent_prim = _find_link_prim(robot_prim, parent_link)
        if not parent_prim:
            print(f"    SKIP joint '{jname}': parent '{parent_link}' not found")
            continue

        marker_path = f"{parent_prim.GetPath()}/joint_marker_{jname}"
        sphere = UsdGeom.Sphere.Define(stage, marker_path)
        sphere.CreateRadiusAttr(JOINT_MARKER_RADIUS)
        sphere.CreateDisplayColorAttr([Gf.Vec3f(*JOINT_DEBUG_COLOR)])

        # parent link 좌표계에서 joint origin 위치로 이동
        xform = UsdGeom.Xformable(sphere.GetPrim())
        xform.AddTranslateOp().Set(Gf.Vec3d(*origin_xyz))

        print(f"    [DEBUG] joint '{jname}' marker @ {parent_link} + {origin_xyz}")


# ============================================================
# 메인
# ============================================================
def main():
    # 입력 파일 확인
    print("\n[0] 입력 파일 확인...")
    if not urdf_path.exists():
        print(f"  ERROR: URDF 없음: {urdf_path}")
        simulation_app.close()
        sys.exit(1)

    for link_name, usdz_path in link_usdz_map.items():
        status = "OK" if usdz_path.exists() else "없음"
        print(f"  {link_name}: {usdz_path.name} [{status}]")

    stage = omni.usd.get_context().get_stage()

    # 1. 장면 설정
    print("\n[1/4] 장면 설정...")
    setup_scene(stage)
    for _ in range(5):
        simulation_app.update()

    # 2. URDF 임포트
    print("\n[2/4] URDF 임포트 (관절 구조 생성)...")
    robot_path = import_urdf_articulation(
        stage,
        urdf_path,
        free_base=args.free_base,
        mass_scale=args.mass_scale,
    )
    for _ in range(10):
        simulation_app.update()

    # URDF importer가 /colliders/ 루트에 별도 생성한 충돌체 완전 제거
    # (vhacd_collision 이 담당하므로 이중 충돌 방지)
    _disable_collisions_under(stage, "/colliders")

    # 3. 가우시안 USDZ 부착 + VHACD collision parts
    print(f"\n[3/4] 가우시안 + VHACD collision parts 부착... (show_collision={DEBUG_COLORS})")
    attach_gaussian_usdz_to_links(
        stage, robot_path, link_usdz_map, links, debug=DEBUG_COLORS
    )
    add_joint_debug_markers(stage, robot_path, joints, links, debug=DEBUG_COLORS)
    for _ in range(10):
        simulation_app.update()

    # 4. USD 파일 저장
    output_name = (
        "articulated_gaussian_pickable.usd"
        if args.free_base
        else "articulated_gaussian_physics_ready.usd"
    )
    output_usd = output_dir / output_name
    stage.Export(str(output_usd))
    print(f"\n[4/4] USD 저장: {output_usd}")

    if args.exit_after_export:
        simulation_app.close()
        print("\n완료! (exit_after_export)")
        return

    # 시뮬레이션 루프
    print("\n시뮬레이션 실행 중... (창을 닫으면 종료)")
    try:
        while simulation_app.is_running():
            simulation_app.update()
    except KeyboardInterrupt:
        pass

    simulation_app.close()
    print("\n완료!")


if __name__ == "__main__":
    main()
