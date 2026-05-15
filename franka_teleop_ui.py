# ABOUTME: Franka teleop UI with optional wrist (joint 5/6/7) override on top of position IK.
# ABOUTME: Position is solved by differential IK; the user can override the wrist DOFs in degrees from the UI.
#!/usr/bin/env python3
"""
Spawn Franka + teleop UI in Isaac Sim.

EE position is followed by damped-least-squares IK. On top of that the user can
OVERRIDE the wrist joints (joint 5/6/7) directly via UI sliders in degrees —
useful when the default downward orientation doesn't suit the grasp. Toggle
"Override Wrist" to enable; sliders default to 0° and the toggle defaults OFF
so the baseline behaviour is pure 3-DOF position teleop.
"""

import argparse
import math
from pathlib import Path

import numpy as np
from isaacsim import SimulationApp


REPO_DIR = Path(__file__).resolve().parent


DEFAULT_TARGET = {"x": 0.5, "y": 0.0, "z": 0.4}
WORKSPACE_LIMITS = {
    "x": (0.25, 0.75),
    "y": (-0.45, 0.45),
    "z": (0.08, 0.75),
}
DOWNWARD_ORIENTATION = np.array([[0.0, 1.0, 0.0, 0.0]])
IK_CFG = {"scale": 0.5, "damping": 0.05}
PICK_LINK_NAME = "link_1"
PICK_PLACE_Y_OFFSET = 0.22
PICK_APPROACH_HEIGHT = 0.18
PICK_GRASP_HEIGHT_OFFSET = 0.035
PICK_SETTLE_FRAMES = 45

# Franka Panda joint limits (radians) — official spec.
# Used to clamp wrist override sliders so we never command an out-of-range angle.
WRIST_JOINT_LIMITS_DEG = {
    5: (-166.0, 166.0),   # joint 5: forearm roll
    6: (-1.0,   215.0),   # joint 6: wrist pitch (note: highly asymmetric)
    7: (-166.0, 166.0),   # joint 7: hand roll (gripper rotation about approach axis)
}


def parse_args():
    parser = argparse.ArgumentParser(description="Spawn Franka + teleop UI.")
    parser.add_argument("--object_name", default=None,
                        help="Object name; if --stage is omitted, derives stage from <repo>/<object_name>/<object_name>_spawn_scene.usd")
    parser.add_argument("--stage", type=Path, default=None)
    parser.add_argument("--headless", action="store_true")
    parser.add_argument("--exit_after_setup", action="store_true")
    return parser.parse_args()


ARGS = parse_args()
if ARGS.stage is None and ARGS.object_name:
    ARGS.stage = REPO_DIR / ARGS.object_name / f"{ARGS.object_name}_spawn_scene.usd"
simulation_app = SimulationApp({"headless": ARGS.headless})

import omni.ui as ui
import omni.usd
from isaacsim.core.api import World
from isaacsim.robot.manipulators.examples.franka.franka_experimental import (
    FrankaExperimental,
)
from pxr import Gf, Sdf, Usd, UsdGeom, UsdPhysics, UsdShade, Vt


# Object root is auto-discovered: parent prim of any PhysicsArticulationRootAPI.
GRIPPER_ROOT_PATH = "/World/Franka/panda_hand"
OBJECT_STATIC_FRICTION = 2.4
OBJECT_DYNAMIC_FRICTION = 1.8
OBJECT_LINK_MATERIAL_ROOT = "/World/PhysicsMaterials/ObjectLinks"
GRIPPER_STATIC_FRICTION = 3.0
GRIPPER_DYNAMIC_FRICTION = 2.2
GRIPPER_STIFFNESS = 2400.0
GRIPPER_DAMPING = 180.0
GRIPPER_MAX_FORCE = 1800.0
GRIPPER_DOF_INDICES = [7, 8]


class TeleopUI:
    def __init__(self, object_link_names=None):
        self._window = None
        self._x_model = None
        self._y_model = None
        self._z_model = None
        self._follow_model = None
        self._wrist_override_model = None
        self._wrist_models = {}  # joint_idx -> SimpleFloatModel (degrees)
        self._ee_label = None
        self._object_link_names = list(object_link_names or [])
        self._object_friction_models = {}
        self._gripper_open_req = False
        self._gripper_close_req = False
        self._home_req = False
        self._apply_object_friction_req = False
        self._pick_place_req = False
        self._object_home_req = False

    def build(self):
        self._window = ui.Window("Franka Teleop (6-DOF)", width=440, height=820)
        with self._window.frame:
            with ui.VStack(spacing=6):
                ui.Label("─── Target Position (m) ───", height=22, alignment=ui.Alignment.CENTER)
                for axis, key in [("X", "x"), ("Y", "y"), ("Z", "z")]:
                    lo, hi = WORKSPACE_LIMITS[key]
                    with ui.HStack(height=28):
                        ui.Label(axis, width=20)
                        model = ui.SimpleFloatModel()
                        model.set_value(DEFAULT_TARGET[key])
                        setattr(self, f"_{key}_model", model)
                        ui.FloatDrag(model=model, min=lo, max=hi, step=0.005)

                ui.Spacer(height=8)
                ui.Label("─── Wrist Override (deg) ───", height=22, alignment=ui.Alignment.CENTER)
                with ui.HStack(height=28):
                    ui.Label("Override Wrist", width=130)
                    self._wrist_override_model = ui.SimpleBoolModel()
                    self._wrist_override_model.set_value(False)
                    ui.CheckBox(model=self._wrist_override_model)
                for joint_idx, (lo, hi) in WRIST_JOINT_LIMITS_DEG.items():
                    with ui.HStack(height=28):
                        ui.Label(f"joint_{joint_idx}", width=70)
                        model = ui.SimpleFloatModel()
                        model.set_value(0.0)
                        self._wrist_models[joint_idx] = model
                        ui.FloatDrag(model=model, min=lo, max=hi, step=0.5)

                ui.Spacer(height=8)
                ui.Label("─── Control ───", height=22, alignment=ui.Alignment.CENTER)
                with ui.HStack(height=28):
                    ui.Label("Follow Target", width=105)
                    self._follow_model = ui.SimpleBoolModel()
                    self._follow_model.set_value(False)
                    ui.CheckBox(model=self._follow_model)

                ui.Spacer(height=4)
                with ui.HStack(height=34):
                    ui.Button(
                        "Open Gripper",
                        clicked_fn=lambda: setattr(self, "_gripper_open_req", True),
                    )
                    ui.Button(
                        "Close Gripper",
                        clicked_fn=lambda: setattr(self, "_gripper_close_req", True),
                    )

                ui.Button(
                    "Home",
                    height=34,
                    clicked_fn=lambda: setattr(self, "_home_req", True),
                )

                ui.Spacer(height=4)
                ui.Label("─── Scripted Object Test ───", height=22, alignment=ui.Alignment.CENTER)
                ui.Button(
                    f"Pick {PICK_LINK_NAME} +Y Place",
                    height=34,
                    clicked_fn=lambda: setattr(self, "_pick_place_req", True),
                )
                ui.Button(
                    "Object Home",
                    height=34,
                    clicked_fn=lambda: setattr(self, "_object_home_req", True),
                )

                ui.Spacer(height=8)
                ui.Label("─── Current EE ───", height=22, alignment=ui.Alignment.CENTER)
                self._ee_label = ui.Label(
                    "X: --   Y: --   Z: --",
                    height=22,
                    alignment=ui.Alignment.CENTER,
                )

                ui.Spacer(height=8)
                ui.Label("─── Object Link Friction ───", height=22, alignment=ui.Alignment.CENTER)
                if self._object_link_names:
                    with ui.HStack(height=22):
                        ui.Label("Link", width=85)
                        ui.Label("Static", width=125)
                        ui.Label("Dynamic", width=125)
                    for link_name in self._object_link_names:
                        static_model = ui.SimpleFloatModel()
                        static_model.set_value(OBJECT_STATIC_FRICTION)
                        dynamic_model = ui.SimpleFloatModel()
                        dynamic_model.set_value(OBJECT_DYNAMIC_FRICTION)
                        self._object_friction_models[link_name] = (static_model, dynamic_model)
                        with ui.HStack(height=28):
                            ui.Label(link_name, width=85)
                            ui.FloatDrag(model=static_model, min=0.0, max=10.0, step=0.05, width=125)
                            ui.FloatDrag(model=dynamic_model, min=0.0, max=10.0, step=0.05, width=125)
                    ui.Button(
                        "Apply Object Friction",
                        height=34,
                        clicked_fn=lambda: setattr(self, "_apply_object_friction_req", True),
                    )
                else:
                    ui.Label("No object collision links found", height=22, alignment=ui.Alignment.CENTER)

    @property
    def target_xyz(self):
        return np.array([
            self._x_model.as_float,
            self._y_model.as_float,
            self._z_model.as_float,
        ])

    @property
    def follow_enabled(self):
        return bool(self._follow_model.as_bool)

    @property
    def wrist_override_enabled(self):
        return bool(self._wrist_override_model.as_bool)

    @property
    def wrist_targets_rad(self):
        """{joint_idx: target_angle_radians} for joints 5/6/7."""
        return {
            j: math.radians(model.as_float)
            for j, model in self._wrist_models.items()
        }

    def consume_gripper_open(self):
        value, self._gripper_open_req = self._gripper_open_req, False
        return value

    def consume_gripper_close(self):
        value, self._gripper_close_req = self._gripper_close_req, False
        return value

    def consume_home(self):
        value, self._home_req = self._home_req, False
        return value

    def consume_apply_object_friction(self):
        value, self._apply_object_friction_req = self._apply_object_friction_req, False
        return value

    def consume_pick_place(self):
        value, self._pick_place_req = self._pick_place_req, False
        return value

    def consume_object_home(self):
        value, self._object_home_req = self._object_home_req, False
        return value

    @property
    def object_friction_values(self):
        values = {}
        for link_name, (static_model, dynamic_model) in self._object_friction_models.items():
            values[link_name] = (static_model.as_float, dynamic_model.as_float)
        return values

    def disable_follow(self):
        if self._follow_model is not None:
            self._follow_model.set_value(False)

    def update_ee_display(self, pos):
        if self._ee_label is not None:
            self._ee_label.text = f"X:{pos[0]:.3f}   Y:{pos[1]:.3f}   Z:{pos[2]:.3f}"


class EEController:
    def __init__(self, robot):
        self._robot = robot
        # Optional wrist override applied AFTER each IK step.
        # None = pure IK (default behavior, 3-DOF position teleop).
        # dict {5: rad, 6: rad, 7: rad} = override those joints with given values.
        self._wrist_override_rad = None

    def set_wrist_override(self, override_rad):
        """Pass a dict like {5: rad, 6: rad, 7: rad} to override, or None to disable."""
        self._wrist_override_rad = override_rad

    @staticmethod
    def clamp(xyz):
        return np.array([
            float(np.clip(xyz[0], *WORKSPACE_LIMITS["x"])),
            float(np.clip(xyz[1], *WORKSPACE_LIMITS["y"])),
            float(np.clip(xyz[2], *WORKSPACE_LIMITS["z"])),
        ])

    def step(self, target_xyz):
        current_dofs, current_pos, current_ori = self._robot.get_current_state()
        jacobians = self._robot.get_jacobian_matrices().numpy()
        ee_idx = self._robot.end_effector_link_index
        jacobian = jacobians[:, ee_idx - 1, :, :7]

        delta = self._robot.differential_inverse_kinematics(
            jacobian_end_effector=jacobian,
            current_position=current_pos,
            current_orientation=current_ori,
            goal_position=target_xyz.reshape(1, 3),
            goal_orientation=DOWNWARD_ORIENTATION,
            method="damped-least-squares",
            method_cfg=IK_CFG,
        )

        new_q = current_dofs[:, :7] + delta

        # Wrist override: replace IK-solved values with user-commanded angles.
        # Joint 5/6/7 indices in the 7-DOF arm vector are 4/5/6 (0-based).
        # Position IK still tries to track the EE target; overriding the wrist
        # joints will pull the actual EE off the goal a bit, but joint 7 alone
        # has near-zero effect on EE position because it rotates about the
        # approach axis. Joints 5/6 will produce more drift — that's the
        # tradeoff for explicit orientation control.
        if self._wrist_override_rad is not None:
            for joint_num, angle_rad in self._wrist_override_rad.items():
                arm_idx = joint_num - 1
                if 0 <= arm_idx < 7:
                    new_q[0, arm_idx] = float(angle_rad)

        self._robot.set_dof_position_targets(new_q, dof_indices=list(range(7)))


class TargetMarker:
    def __init__(self, prim_path="/World/TargetMarker"):
        stage = omni.usd.get_context().get_stage()
        sphere = UsdGeom.Sphere.Define(stage, prim_path)
        sphere.GetRadiusAttr().Set(0.025)
        sphere.GetDisplayColorAttr().Set(Vt.Vec3fArray([Gf.Vec3f(1.0, 0.45, 0.0)]))
        xformable = UsdGeom.Xformable(sphere.GetPrim())
        self._translate_op = xformable.AddTranslateOp(UsdGeom.XformOp.PrecisionDouble)
        self._translate_op.Set(Gf.Vec3d(0.5, 0.0, 0.4))

    def set_position(self, x, y, z):
        self._translate_op.Set(Gf.Vec3d(float(x), float(y), float(z)))


class ScriptedPickPlace:
    def __init__(self, robot, controller):
        self._robot = robot
        self._controller = controller
        self._steps = []
        self._index = 0
        self._frames_left = 0
        self._active = False
        self._current_target = None

    @property
    def active(self):
        return self._active

    def start(self, grasp_xyz):
        grasp_xyz = self._controller.clamp(grasp_xyz)
        approach = grasp_xyz + np.array([0.0, 0.0, PICK_APPROACH_HEIGHT])
        lifted = grasp_xyz + np.array([0.0, 0.0, PICK_APPROACH_HEIGHT])
        place = grasp_xyz + np.array([0.0, PICK_PLACE_Y_OFFSET, 0.0])
        place = self._controller.clamp(place)
        place_above = place + np.array([0.0, 0.0, PICK_APPROACH_HEIGHT])

        self._steps = [
            ("open", None, 15),
            ("move", approach, 90),
            ("move", grasp_xyz, 75),
            ("close", None, PICK_SETTLE_FRAMES),
            ("move", lifted, 75),
            ("move", place_above, 100),
            ("move", place, 75),
            ("open", None, PICK_SETTLE_FRAMES),
            ("move", place_above, 60),
        ]
        self._index = 0
        self._frames_left = 0
        self._current_target = None
        self._active = True
        print(
            "[FrankaTeleop] scripted pick-place start: "
            f"grasp=({grasp_xyz[0]:.3f}, {grasp_xyz[1]:.3f}, {grasp_xyz[2]:.3f}), "
            f"place_y_offset={PICK_PLACE_Y_OFFSET:.3f}"
        )

    def step(self):
        if not self._active:
            return None

        if self._frames_left <= 0:
            if self._index >= len(self._steps):
                self._active = False
                self._current_target = None
                print("[FrankaTeleop] scripted pick-place complete")
                return None

            action, target, frames = self._steps[self._index]
            self._index += 1
            self._frames_left = frames
            self._current_target = target
            if action == "open":
                self._robot.open_gripper()
            elif action == "close":
                self._robot.close_gripper()

        self._frames_left -= 1
        if self._current_target is not None:
            target = self._controller.clamp(self._current_target)
            self._controller.step(target)
            return target
        return None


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


def iter_collision_prims(root_prim):
    if not root_prim or not root_prim.IsValid():
        return
    for prim in Usd.PrimRange(root_prim):
        if not prim.HasAPI(UsdPhysics.CollisionAPI):
            continue
        enabled_attr = prim.GetAttribute("physics:collisionEnabled")
        if enabled_attr and enabled_attr.HasAuthoredValueOpinion() and enabled_attr.Get() is False:
            continue
        yield prim


def apply_material_to_subtree(stage, root_path, material_path):
    root_prim = stage.GetPrimAtPath(root_path)
    if not root_prim.IsValid():
        return 0
    count = 0
    for prim in iter_collision_prims(root_prim):
        bind_physics_material(prim, material_path)
        count += 1
    return count


def discover_articulation_prims(stage):
    out = []
    for prim in stage.Traverse():
        if prim.HasAPI(UsdPhysics.ArticulationRootAPI):
            out.append(prim)
    return out


def object_root_prim(stage):
    arts = discover_articulation_prims(stage)
    if not arts:
        return None
    art = arts[0]
    parent = art.GetParent()
    if parent and parent.IsValid() and parent.GetPath() != Sdf.Path("/"):
        return parent
    return art


def link_name_for_collision_prim(prim):
    path_parts = str(prim.GetPath()).split("/")
    for part in reversed(path_parts):
        if part.startswith("link_"):
            return part
    return prim.GetName()


def object_collision_prims_by_link(stage):
    root_prim = object_root_prim(stage)
    if root_prim is None:
        return {}

    by_link = {}
    for prim in iter_collision_prims(root_prim):
        link_name = link_name_for_collision_prim(prim)
        by_link.setdefault(link_name, []).append(prim)
    return dict(sorted(by_link.items()))


def configure_object_link_materials(stage, friction_by_link=None):
    friction_by_link = friction_by_link or {}
    by_link = object_collision_prims_by_link(stage)
    bound_count = 0

    for link_name, prims in by_link.items():
        static_friction, dynamic_friction = friction_by_link.get(
            link_name,
            (OBJECT_STATIC_FRICTION, OBJECT_DYNAMIC_FRICTION),
        )
        material_path = f"{OBJECT_LINK_MATERIAL_ROOT}/{link_name}_GripMaterial"
        create_physics_material(
            stage,
            material_path,
            static_friction=static_friction,
            dynamic_friction=dynamic_friction,
        )
        for prim in prims:
            bind_physics_material(prim, material_path)
            bound_count += 1

    return by_link, bound_count


def world_bbox_for_link(stage, link_name):
    root_prim = object_root_prim(stage)
    if root_prim is None:
        return None

    bbox_cache = UsdGeom.BBoxCache(
        Usd.TimeCode.Default(),
        [UsdGeom.Tokens.default_, UsdGeom.Tokens.render, UsdGeom.Tokens.proxy, UsdGeom.Tokens.guide],
    )
    bbox = None
    for prim in Usd.PrimRange(root_prim):
        if link_name not in str(prim.GetPath()):
            continue
        if not prim.HasAPI(UsdPhysics.CollisionAPI):
            continue
        if not prim.IsA(UsdGeom.Boundable):
            continue
        prim_bbox = bbox_cache.ComputeWorldBound(prim).ComputeAlignedBox()
        if prim_bbox.IsEmpty():
            continue
        if bbox is None:
            bbox = Gf.Range3d(prim_bbox.GetMin(), prim_bbox.GetMax())
        else:
            current_min = bbox.GetMin()
            current_max = bbox.GetMax()
            next_min = prim_bbox.GetMin()
            next_max = prim_bbox.GetMax()
            bbox = Gf.Range3d(
                Gf.Vec3d(
                    min(current_min[0], next_min[0]),
                    min(current_min[1], next_min[1]),
                    min(current_min[2], next_min[2]),
                ),
                Gf.Vec3d(
                    max(current_max[0], next_max[0]),
                    max(current_max[1], next_max[1]),
                    max(current_max[2], next_max[2]),
                ),
            )
    return bbox


def grasp_target_for_link(stage, link_name):
    bbox = world_bbox_for_link(stage, link_name)
    if bbox is None or bbox.IsEmpty():
        return None
    center = np.array(bbox.GetMidpoint(), dtype=float)
    max_point = np.array(bbox.GetMax(), dtype=float)
    target = center.copy()
    target[2] = max_point[2] + PICK_GRASP_HEIGHT_OFFSET
    return target


def record_object_home(stage):
    home = {}
    root = object_root_prim(stage)
    if root is None:
        return home
    targets = [root]
    for art in discover_articulation_prims(stage):
        if str(art.GetPath()).startswith(str(root.GetPath())) and art != root:
            targets.append(art)
    for prim in targets:
        xformable = UsdGeom.Xformable(prim)
        if not xformable:
            continue
        home[str(prim.GetPath())] = xformable.GetLocalTransformation()
    return home


def zero_physics_velocity(prim):
    for attr_name in ["physics:velocity", "physics:angularVelocity"]:
        attr = prim.GetAttribute(attr_name)
        if attr and attr.IsValid():
            try:
                attr.Set(Gf.Vec3f(0.0, 0.0, 0.0))
            except Exception:
                try:
                    attr.Set(Gf.Vec3d(0.0, 0.0, 0.0))
                except Exception:
                    pass


def restore_object_home(stage, home):
    restored = 0
    for path, matrix in home.items():
        prim = stage.GetPrimAtPath(path)
        if not prim.IsValid():
            continue
        xformable = UsdGeom.Xformable(prim)
        xformable.ClearXformOpOrder()
        xformable.AddTransformOp().Set(matrix)
        for child in Usd.PrimRange(prim):
            zero_physics_velocity(child)
        restored += 1
    return restored


def configure_gripper_joint_drive(stage, joint_path, stiffness, damping, max_force):
    joint_prim = stage.GetPrimAtPath(joint_path)
    if not joint_prim.IsValid():
        return False
    joint = UsdPhysics.PrismaticJoint(joint_prim)
    if not joint:
        return False
    drive = UsdPhysics.DriveAPI.Apply(joint_prim, "linear")
    drive.CreateTypeAttr("force").Set("force")
    drive.CreateStiffnessAttr(float(stiffness)).Set(float(stiffness))
    drive.CreateDampingAttr(float(damping)).Set(float(damping))
    drive.CreateMaxForceAttr(float(max_force)).Set(float(max_force))
    return True


def configure_gripper(stage):
    joint_paths = [
        f"{GRIPPER_ROOT_PATH}/panda_finger_joint1",
        f"{GRIPPER_ROOT_PATH}/panda_finger_joint2",
    ]
    configured = 0
    for joint_path in joint_paths:
        configured += int(
            configure_gripper_joint_drive(
                stage,
                joint_path,
                stiffness=GRIPPER_STIFFNESS,
                damping=GRIPPER_DAMPING,
                max_force=GRIPPER_MAX_FORCE,
            )
        )
    return configured


def configure_contact_materials(stage):
    gripper_material = create_physics_material(
        stage,
        "/World/PhysicsMaterials/FrankaGripMaterial",
        static_friction=GRIPPER_STATIC_FRICTION,
        dynamic_friction=GRIPPER_DYNAMIC_FRICTION,
    )

    object_links, object_count = configure_object_link_materials(stage)
    gripper_count = apply_material_to_subtree(stage, GRIPPER_ROOT_PATH, gripper_material)
    return object_links, object_count, gripper_count


def maybe_open_stage():
    if ARGS.stage is None:
        return
    if not ARGS.stage.exists():
        raise FileNotFoundError(f"Stage not found: {ARGS.stage}")
    omni.usd.get_context().open_stage(str(ARGS.stage))
    for _ in range(90):
        simulation_app.update()


def ensure_ground(world, stage):
    if not stage.GetPrimAtPath("/World/defaultGroundPlane").IsValid():
        world.scene.add_default_ground_plane()


def main():
    maybe_open_stage()

    world = World(
        stage_units_in_meters=1.0,
        physics_dt=1.0 / 60.0,
        rendering_dt=1.0 / 60.0,
    )
    stage = omni.usd.get_context().get_stage()
    ensure_ground(world, stage)

    franka_exists = stage.GetPrimAtPath("/World/Franka").IsValid()
    robot = FrankaExperimental(
        robot_path="/World/Franka",
        create_robot=not franka_exists,
    )

    configured_gripper_joints = configure_gripper(stage)
    world.reset()
    configured_gripper_joints = max(configured_gripper_joints, configure_gripper(stage))
    robot.reset_to_default_pose()
    object_links, object_material_count, gripper_material_count = configure_contact_materials(stage)
    object_home = record_object_home(stage)

    warmup_steps = 5 if ARGS.exit_after_setup else 60
    for _ in range(warmup_steps):
        world.step(render=True)

    marker = TargetMarker("/World/TargetMarker")
    ui_panel = TeleopUI(object_link_names=object_links.keys())
    ui_panel.build()
    controller = EEController(robot)
    scripted_pick_place = ScriptedPickPlace(robot, controller)

    print("[FrankaTeleop] ready.")
    print(f"[FrankaTeleop] stage: {ARGS.stage if ARGS.stage else '(fresh stage)'}")
    print(
        "[FrankaTeleop] grip tuning: "
        f"gripper_joints={configured_gripper_joints}, "
        f"drive(stiffness={GRIPPER_STIFFNESS}, damping={GRIPPER_DAMPING}, max_force={GRIPPER_MAX_FORCE})"
    )
    print(
        "[FrankaTeleop] friction tuning: "
        f"object_links={len(object_links)}, "
        f"object_colliders={object_material_count} (mu_s={OBJECT_STATIC_FRICTION}, mu_d={OBJECT_DYNAMIC_FRICTION}), "
        f"gripper_colliders={gripper_material_count} (mu_s={GRIPPER_STATIC_FRICTION}, mu_d={GRIPPER_DYNAMIC_FRICTION})"
    )

    if ARGS.exit_after_setup:
        return

    while simulation_app.is_running():
        world.step(render=True)

        target = ui_panel.target_xyz
        clamped = controller.clamp(target)
        marker.set_position(*clamped)

        # Push wrist-override state to the controller every frame so toggling
        # the checkbox or moving sliders takes effect immediately.
        if ui_panel.wrist_override_enabled:
            controller.set_wrist_override(ui_panel.wrist_targets_rad)
        else:
            controller.set_wrist_override(None)

        if ui_panel.consume_home():
            ui_panel.disable_follow()
            robot.reset_to_default_pose()

        if ui_panel.consume_gripper_open():
            robot.open_gripper()
        if ui_panel.consume_gripper_close():
            robot.close_gripper()
        if ui_panel.consume_object_home():
            ui_panel.disable_follow()
            scripted_pick_place._active = False
            restored = restore_object_home(stage, object_home)
            world.reset()
            configure_gripper(stage)
            robot.reset_to_default_pose()
            object_links, object_material_count = configure_object_link_materials(
                stage,
                ui_panel.object_friction_values,
            )
            print(f"[FrankaTeleop] object home restored prims={restored}, colliders={object_material_count}")
        if ui_panel.consume_pick_place():
            ui_panel.disable_follow()
            grasp_target = grasp_target_for_link(stage, PICK_LINK_NAME)
            if grasp_target is None:
                print(f"[FrankaTeleop] pick-place failed: no bbox for {PICK_LINK_NAME}")
            else:
                scripted_pick_place.start(grasp_target)
        if ui_panel.consume_apply_object_friction():
            object_links, object_material_count = configure_object_link_materials(
                stage,
                ui_panel.object_friction_values,
            )
            print(
                "[FrankaTeleop] updated object friction: "
                + ", ".join(
                    f"{link}(mu_s={values[0]:.2f}, mu_d={values[1]:.2f})"
                    for link, values in ui_panel.object_friction_values.items()
                )
                + f" colliders={object_material_count}"
            )

        scripted_target = scripted_pick_place.step()
        if scripted_target is not None:
            marker.set_position(*scripted_target)
        elif ui_panel.follow_enabled:
            controller.step(clamped)

        _, ee_pos, _ = robot.get_current_state()
        ui_panel.update_ee_display(ee_pos[0])


if __name__ == "__main__":
    try:
        main()
    finally:
        simulation_app.close()
