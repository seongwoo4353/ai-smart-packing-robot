"""Self-contained MuJoCo scene with the planner-selected box and wrist RGB-D camera.

Coordinates are metres in the robot BASE frame. Product sizes and box corners
come from the planning team's MongoDB export; masses and friction are provisional.
"""

from __future__ import annotations

import json
import math
from pathlib import Path
import xml.etree.ElementTree as ET

import mujoco
import numpy as np

from .layout import bounds_in_box, instance_products, outside_box_mm, plan_poses, table_poses, xyz_vector

PACKAGE = Path(__file__).resolve().parents[1]
REPO = PACKAGE.parents[2]
SEED = REPO / "ws/src/packing_planner/config/mongo_seed.json"
ROBOT = PACKAGE / "assets/robot.xml"
HOME = np.deg2rad([0.0, 0.0, 90.0, 0.0, 90.0, 0.0])
ACT_HOME = np.deg2rad([0.0, 14.1, 73.9, 0.1, 91.9, 180.0])
TABLE_Z = 0.0348
DEFAULT_BOX = "B002"
BOX_WALL_M = .003
DEFAULT_PRODUCTS = ("P002",)
# 손목 카메라 자리. "real_hand_eye" = 실물 robot.yaml T_gripper2camera 의 x · y · 방향 (기준선 v1.5, 12-02 22:40)
#   / "gazebo" = v1.4 까지 (Gazebo m0609_rg2.sdf). 둘 차이: 옆 9.3 · 14.2 mm, 방향 1.9° [확인됨].
#   높이(z)는 Gazebo 값 유지: 실물 보정은 TCP 길이가 지금과 달랐을 수 있고 z_correction +31 mm 를 쓰는 중이라
#   z 는 믿기 어려움 [추정]. 둘의 z 차이는 5.5 mm.
CAMERA_MOUNT = "real_hand_eye"
GAZEBO_CAMERA_POS_M = np.array([.0224997, .0625003, .0236])
GAZEBO_CAMERA_QUAT = np.array([0, -.0000055098, 1, -.0000018366])
TCP_ALONG_LINK6_M = .206                         # observe() 의 손끝 206 mm 와 같음
OPTICAL_TO_MJ = np.diag([1.0, -1.0, -1.0])       # sim_realsense.MJ_TO_OPTICAL 의 역 (자기 자신)


def viewer_reset_to_zero(model, data) -> bool:
    if data.time != 0:
        return False
    addresses = [model.joint(f"joint_{i}").qposadr[0] for i in range(1, 7)]
    return np.max(np.abs(data.qpos[addresses])) <= 1e-8


def restore_home_after_viewer_reset(model, data) -> bool:
    """뷰어 Reset이 만든 영점 자세를 물리 스텝 전에 홈으로 복원한다."""
    if not viewer_reset_to_zero(model, data):
        return False
    addresses = [model.joint(f"joint_{i}").qposadr[0] for i in range(1, 7)]
    data.qpos[addresses] = HOME
    data.qvel[:] = 0
    data.ctrl[:6] = HOME
    mujoco.mj_forward(model, data)
    return True


def _vec(values) -> str:
    return " ".join(f"{float(v):.9g}" for v in values)


def step_arm_servo(model, data, arm_dofs, steps):
    """정책과 뷰어에서 같은 중력 보상 서보를 사용한다."""
    for _ in range(steps):
        mujoco.mj_forward(model, data)
        data.qfrc_applied[arm_dofs] = data.qfrc_bias[arm_dofs]
        mujoco.mj_step(model, data)


def _box_pose(spec: dict) -> tuple[float, float, float, float]:
    """Match packing_planner.box_frame.box_pose_from_corners for the selected DB box."""
    points = [(c["x"], c["y"], c["z"]) for c in spec["corners"]]
    length, width = spec["length"], spec["width"]
    best = None
    for a in range(4):
        for b in range(a + 1, 4):
            rest = [k for k in range(4) if k not in (a, b)]
            error = abs(math.dist(points[a][:2], points[b][:2]) - length)
            error += abs(math.dist(points[rest[0]][:2], points[rest[1]][:2]) - length)
            if best is None or error < best[0]:
                best = (error, (a, b), rest)

    def angle(pair):
        i, j = pair
        if points[j][0] < points[i][0]:
            i, j = j, i
        return math.atan2(points[j][1] - points[i][1], points[j][0] - points[i][0])

    a1, a2 = angle(best[1]), angle(best[2])
    yaw = math.atan2(math.sin(a1) + math.sin(a2), math.cos(a1) + math.cos(a2))
    cx, cy, cz = (sum(p[k] for p in points) / 4000.0 for k in range(3))
    l, w = length / 2000.0, width / 2000.0
    return (cx - (math.cos(yaw) * l - math.sin(yaw) * w),
            cy - (math.sin(yaw) * l + math.cos(yaw) * w), cz, yaw)


def _add_box(world: ET.Element, spec: dict, pose: tuple) -> None:
    x, y, z, yaw = pose
    body = ET.SubElement(world, "body", name=f"box_{spec['box_id']}", pos=_vec((x, y, z)),
                         quat=_vec((math.cos(yaw / 2), 0, 0, math.sin(yaw / 2))))
    length, width, height = (spec[k] / 1000.0 for k in ("length", "width", "height"))
    thick = BOX_WALL_M
    ET.SubElement(body, "geom", name="box_floor", type="box",
                  pos=_vec((length / 2, width / 2, -thick / 2)),
                  size=_vec((length / 2 + thick, width / 2 + thick, thick / 2)),
                  rgba=".65 .42 .20 1", friction=".8 .02 .001")
    walls = (
        ("near", (-thick / 2, width / 2, height / 2), (thick / 2, width / 2 + thick, height / 2)),
        ("far", (length + thick / 2, width / 2, height / 2), (thick / 2, width / 2 + thick, height / 2)),
        ("left", (length / 2, -thick / 2, height / 2), (length / 2, thick / 2, height / 2)),
        ("right", (length / 2, width + thick / 2, height / 2), (length / 2, thick / 2, height / 2)),
    )
    for name, pos, size in walls:
        ET.SubElement(body, "geom", name=f"box_{name}", type="box", pos=_vec(pos),
                      size=_vec(size), rgba=".61 .38 .18 1", friction=".8 .02 .001")


def _add_product(world, key, spec, pose):
    pid = spec["product_id"]
    size = [spec[k]/2000 for k in ("length","width","height")]
    body = ET.SubElement(world, "body", name=f"item_{key}",
                         pos=_vec(pose.xyz), quat=_vec(pose.quat))
    ET.SubElement(body, "freejoint", name=f"item_{key}_free")
    visual_name = "oreo_pack_visual" if pid == key == "P002" else f"item_{key}_visual"
    ET.SubElement(body, "geom", name=visual_name, type="mesh", mesh=f"pack_{pid}",
                  material=f"print_{pid}", **{"class":"appearance"})
    attrs = {"class":"collision", "name":f"item_{key}_geom", "mass":str(pose.mass),
             "friction":".8 .02 .001", "condim":"4"}
    if pid == "P004":
        attrs.update(type="cylinder", size=_vec((size[0],size[2])))
    elif pid in ("P006","P007"):
        attrs.update(type="mesh", mesh={"P006":"P006_hex","P007":"P007_frustum"}[pid])
    else:
        attrs.update(type="box", size=_vec(size))
    ET.SubElement(body, "geom", **attrs)


def _add_pack_assets(asset, spec):
    pid = spec["product_id"]
    scale = [spec[k]/2000 for k in ("length","width","height")]
    if pid == "P006":
        scale[:2] = [.045,.045]
    stem = "oreo_pack" if pid == "P002" else f"products/{pid}"
    ET.SubElement(asset,"mesh",name=f"pack_{pid}",file=stem+".obj",scale=_vec(scale))
    ET.SubElement(asset,"texture",name=f"photo_{pid}",type="2d",file=stem+".png")
    ET.SubElement(asset,"material",name=f"print_{pid}",texture=f"photo_{pid}",
                  specular=".08",shininess=".12")


def _add_wrist_camera(asset: ET.Element, wrist: ET.Element) -> None:
    # Gazebo m0609_rg2.sdf의 link_6 기준 visual 원점. STL 단위는 브래킷만 mm.
    ET.SubElement(asset, "mesh", name="d435_visual", file="d435_visual.stl")
    ET.SubElement(asset, "mesh", name="mount_bracket", file="mount_bracket.stl",
                  scale=".001 .001 .001")
    visual = dict(type="mesh", contype="0", conaffinity="0", mass="0")
    ET.SubElement(wrist, "geom", name="wrist_camera_bracket", mesh="mount_bracket",
                  pos="-.010 0 -.002", quat=".70710808 -.70710548 0 0",
                  rgba=".625 .625 .625 1", **visual)
    ET.SubElement(wrist, "geom", name="wrist_camera_housing", mesh="d435_visual",
                  pos="-.01000027 .0625 .02790014",
                  rgba=".52 .53 .54 1", **visual)
    # 렌즈 자리 · 방향은 실물 Hand-Eye 를 따른다 (기준선 v1.5). 겉모양(브래킷 · 본체)은 Gazebo 자리 그대로.
    pos, quat = _wrist_camera_pose(CAMERA_MOUNT)
    ET.SubElement(wrist, "camera", name="wrist_rgbd", pos=_vec(pos), quat=_vec(quat), fovy="43.2")


def _wrist_camera_pose(mount: str) -> tuple[np.ndarray, np.ndarray]:
    """link_6 기준 손목 카메라 (위치 m, quat). MuJoCo 카메라는 −Z 를 보고 Y 가 위."""
    if mount == "gazebo":
        return GAZEBO_CAMERA_POS_M, GAZEBO_CAMERA_QUAT
    from .real_settings import real_hand_eye_mm
    tcp_to_optical = real_hand_eye_mm()
    pos = tcp_to_optical[:3, 3] / 1000 + np.array([0, 0, TCP_ALONG_LINK6_M])
    pos[2] = GAZEBO_CAMERA_POS_M[2]   # 높이는 Gazebo 값 유지 (아래 CAMERA_MOUNT 주석)
    camera_matrix = tcp_to_optical[:3, :3] @ OPTICAL_TO_MJ
    quat = np.zeros(4)
    mujoco.mju_mat2Quat(quat, camera_matrix.flatten())
    return pos, quat


def _selected_box_id(plan, box_id):
    if plan is None:
        return DEFAULT_BOX if box_id is None else box_id
    selected = plan.get("box_id")
    if not isinstance(selected, str) or not selected:
        raise ValueError("계획에 box_id가 필요합니다")
    if box_id is not None and box_id != selected:
        raise ValueError(f"지정한 상자 {box_id}와 계획의 box_id {selected}가 다릅니다")
    return selected


def box_inner_size(model):
    """상자 좌표계 안쪽 길이·폭·높이(m). 바닥은 내부 중앙, 벽은 높이 중앙에 있다."""
    floor = model.geom("box_floor")
    wall = model.geom("box_far")
    return 2 * np.array([floor.pos[0], floor.pos[1], wall.size[2]])


def scene_xml(product_ids=DEFAULT_PRODUCTS, *, plan=None, box_id=None) -> tuple[str, dict, tuple]:
    db = json.loads(SEED.read_text(encoding="utf-8"))
    products = {p["product_id"]: p for p in db["products"]}
    boxes = {b["box_id"]: b for b in db["boxes"]}
    selected = _selected_box_id(plan, box_id)
    if selected not in boxes:
        raise ValueError(f"DB에 없는 상자 {selected!r}. 등록된 ID: {', '.join(boxes)}")
    box = boxes[selected]
    instances = instance_products(product_ids, plan)
    supported = {"P001", "P002", "P003", "P004", "P005", "P006", "P007"}
    missing = set(instances.values()) - (supported & products.keys())
    if missing:
        raise ValueError(f"Unknown product IDs: {missing}")

    root = ET.parse(ROBOT).getroot()
    visual = ET.SubElement(root, "visual")
    ET.SubElement(visual, "global", offwidth="1024", offheight="1024")
    compiler = root.find("compiler")
    compiler.set("meshdir", str(PACKAGE / "assets"))
    asset = root.find("asset")
    ET.SubElement(asset, "mesh", name="P006_hex", file="P006_hex.obj")
    ET.SubElement(asset, "mesh", name="P007_frustum", file="P007_frustum.obj")
    compiler.set("texturedir", str(PACKAGE / "assets"))
    for pid in dict.fromkeys(instances.values()):
        _add_pack_assets(asset, products[pid])
    world = root.find("worldbody")
    ET.SubElement(world, "light", pos=".35 -.2 1.2", dir="0 0 -1", diffuse=".9 .9 .9")
    ET.SubElement(world, "geom", name="workbench", type="box",
                  pos=_vec((.34, 0, TABLE_Z - .02)), size=".6 .325 .02",
                  rgba=".76 .66 .51 1", friction=".8 .02 .001")
    pose = _box_pose(box)
    _add_box(world, box, pose)
    poses = (table_poses(instances, products, TABLE_Z, box, pose, BOX_WALL_M) if plan is None
             else plan_poses(plan, products, pose))
    for (key,pid), start in zip(instances.items(), poses, strict=True):
        _add_product(world, key, products[pid], start)

    wrist = next(b for b in root.iter("body") if b.get("name") == "link_6")
    _add_wrist_camera(asset, wrist)
    ET.SubElement(world, "camera", name="overhead", pos=".45 0 .85",
                  quat="1 0 0 0", fovy="68")
    ET.indent(root)
    return ET.tostring(root, encoding="unicode"), products, pose


class PackingEnv:
    """Policy-ready observation/action loop. All actions are absolute joint targets."""

    def __init__(self, product_ids=DEFAULT_PRODUCTS, target_id=None,
                 image_size=(128, 128), control_dt=0.05, home=HOME,
                 grip_home=0.0, plan=None, box_id=None):
        product_ids = tuple(product_ids)
        self.instances = instance_products(product_ids, plan)
        if target_id is None:
            target_id = next(iter(self.instances))
        if target_id not in self.instances:
            raise ValueError("target_id must appear in product_ids")
        self.box_id = _selected_box_id(plan, box_id)
        xml, self.products, self.box_pose = scene_xml(product_ids, plan=plan, box_id=self.box_id)
        self.model = mujoco.MjModel.from_xml_string(xml)
        self.box_inner_m = box_inner_size(self.model)
        self.data = mujoco.MjData(self.model)
        self.product_ids = tuple(self.instances.values())
        self.target_id = target_id
        self.image_size = tuple(image_size)
        self.control_dt = float(control_dt)
        self.home = np.asarray(home, dtype=float).copy()
        if self.home.shape != (6,):
            raise ValueError("home must contain six joint angles")
        self.grip_home = float(grip_home)
        self.renderer = None
        self.joint_ids = [self.model.joint(f"joint_{i}").id for i in range(1, 7)]
        self.qpos_addr = np.array([self.model.jnt_qposadr[j] for j in self.joint_ids])
        self.dof_addr = np.array([self.model.jnt_dofadr[j] for j in self.joint_ids])
        self.rg2_id = self.model.actuator("rg2").id
        self.wrist_id = self.model.camera("wrist_rgbd").id
        self.goal_box_m = (self.box_inner_m * [.25, .5, 0]).astype(np.float32)
        if plan is not None:
            row = next(row for row in plan["items"] if row["instance_id"] == target_id)
            self.set_goal(target_id, xyz_vector(row["place_center_mm"]) / 1000)
        self.reset()

    def set_goal(self, product_id: str, place_center_box_m) -> None:
        """Set one planner item. Position is the item's bottom-centre in box frame."""
        if product_id not in self.instances:
            raise ValueError(f"Product {product_id} is not in the scene")
        goal = np.asarray(place_center_box_m, dtype=np.float32)
        if goal.shape != (3,) or not np.all(np.isfinite(goal)):
            raise ValueError("place_center_box_m must contain 3 finite coordinates")
        self.target_id = product_id
        self.goal_box_m = goal.copy()

    def reset(self, product_poses_base=None):
        """Optional {product_id: (base_x_m, base_y_m, yaw_rad)} scene reset."""
        mujoco.mj_resetData(self.model, self.data)
        self.data.qpos[self.qpos_addr] = self.home
        self.data.ctrl[:6] = self.home
        self.data.ctrl[self.rg2_id] = self.grip_home
        grip_joints = ("rg2_finger_joint", "rg2_left_inner_knuckle_joint",
                       "rg2_left_inner_finger_joint", "rg2_right_outer_knuckle_joint",
                       "rg2_right_inner_knuckle_joint", "rg2_right_inner_finger_joint")
        for name, sign in zip(grip_joints, (1, -1, 1, -1, -1, 1)):
            self.data.qpos[self.model.joint(name).qposadr[0]] = sign * self.grip_home
        for pid, pose in (product_poses_base or {}).items():
            if pid not in self.instances or len(pose) != 3 or not np.all(np.isfinite(pose)):
                raise ValueError(f"Invalid initial pose for {pid}")
            x, y, yaw = map(float, pose)
            height = self.products[self.instances[pid]]["height"] / 1000.0
            adr = self.model.joint(f"item_{pid}_free").qposadr[0]
            self.data.qpos[adr:adr + 7] = [x, y, TABLE_Z + height / 2 + .002,
                                               math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)]
        mujoco.mj_forward(self.model, self.data)
        return self.observe()

    def _render(self, depth=False, camera="wrist_rgbd"):
        if self.renderer is None:
            self.renderer = mujoco.Renderer(self.model, height=self.image_size[0],
                                            width=self.image_size[1])
        if depth:
            self.renderer.enable_depth_rendering()
        else:
            self.renderer.disable_depth_rendering()
        self.renderer.update_scene(self.data, camera=camera)
        return self.renderer.render().copy()

    def observe(self):
        x, y, z, yaw = self.box_pose
        # Example target; a planner adapter can replace it per episode.
        local_target = self.goal_box_m.copy()
        world_target = np.array([
            x + math.cos(yaw) * local_target[0] - math.sin(yaw) * local_target[1],
            y + math.sin(yaw) * local_target[0] + math.cos(yaw) * local_target[1],
            z + local_target[2]], dtype=np.float32)
        link = self.model.body("link_6").id
        # The documented tool tip is 206 mm along link_6 +Z, which points down at home.
        tcp = self.data.xpos[link] + self.data.xmat[link].reshape(3, 3) @ np.array([0, 0, .206])
        rotation = self.data.xmat[link].reshape(3, 3)
        yaw = math.atan2(rotation[1, 0], rotation[0, 0])
        focal = (self.image_size[0] / 2) / math.tan(math.radians(43.2) / 2)
        return {"rgb": self._render(), "depth_m": self._render(depth=True),
                "joint_pos_rad": self.data.qpos[self.qpos_addr].copy().astype(np.float32),
                "joint_vel_rad_s": self.data.qvel[[self.model.jnt_dofadr[j] for j in self.joint_ids]].copy().astype(np.float32),
                "gripper_joint_rad": float(self.data.qpos[self.model.joint("rg2_finger_joint").qposadr[0]]),
                "tcp_pos_base_m": tcp.astype(np.float32),
                "tcp_yaw_base_rad": float(yaw),
                "camera_intrinsics_px": np.array([focal, focal,
                                                self.image_size[1] / 2, self.image_size[0] / 2], dtype=np.float32),
                "target_product_id": self.instances[self.target_id], "target_instance_id": self.target_id, "box_id": self.box_id,
                "place_center_box_m": local_target, "place_center_base_m": world_target,
                "time_s": float(self.data.time)}

    def step(self, action: dict):
        joint = np.asarray(action["arm_joint_targets_rad"], dtype=float)
        grip = float(action["rg2_target_rad"])
        if joint.shape != (6,) or not np.all(np.isfinite(joint)) or not math.isfinite(grip):
            raise ValueError("Action requires 6 finite arm targets and a finite RG2 target")
        lower, upper = self.model.jnt_range[self.joint_ids].T
        if np.any(joint < lower) or np.any(joint > upper):
            raise ValueError("Arm joint target outside model limits")
        rg2_range = self.model.jnt_range[self.model.joint("rg2_finger_joint").id]
        if not rg2_range[0] <= grip <= rg2_range[1]:
            raise ValueError("RG2 target outside model limits")
        # Simulated command speed guard. This does not replace real robot safety.
        self.data.ctrl[:6] += np.clip(joint - self.data.ctrl[:6], -.05, .05)
        self.data.ctrl[self.rg2_id] += np.clip(grip - self.data.ctrl[self.rg2_id], -.05, .05)
        steps = max(1, round(self.control_dt / self.model.opt.timestep))
        step_arm_servo(self.model, self.data, self.dof_addr, steps)
        return self.observe()

    def metrics(self) -> dict:
        """Ground-truth diagnostics for evaluation, never included in policy input."""
        item = self.data.xpos[self.model.body(f"item_{self.target_id}").id]
        x, y, z, yaw = self.box_pose
        dx, dy = item[0] - x, item[1] - y
        local_x = math.cos(yaw) * dx + math.sin(yaw) * dy
        local_y = -math.sin(yaw) * dx + math.cos(yaw) * dy
        lower, upper = bounds_in_box(self.model, self.data, self.target_id, self.box_pose)
        return {"item_center_base_m": item.copy().tolist(),
                "placement_xy_error_mm": float(math.hypot(local_x - self.goal_box_m[0],
                                                           local_y - self.goal_box_m[1]) * 1000),
                "item_outside_box_mm": outside_box_mm(lower, upper, self.box_inner_m).tolist(),
                "in_box_center": bool(0 <= local_x <= self.box_inner_m[0] and 0 <= local_y <= self.box_inner_m[1]),
                "item_bottom_to_goal_floor_mm": float((lower[2] - self.goal_box_m[2]) * 1000),
                "contact_count": int(self.data.ncon)}

    def close(self):
        if self.renderer is not None:
            self.renderer.close()
            self.renderer = None
