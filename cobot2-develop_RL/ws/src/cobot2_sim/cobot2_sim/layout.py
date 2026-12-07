"""작업대 시작 위치와 PackingPlan 바닥 중심을 MuJoCo 자유 강체 자세로 변환."""
import math
from collections import Counter
from dataclasses import dataclass

import mujoco
import numpy as np

STARTS = ((.42649,-.07447), (.27478,-.21837), (.57426,-.07599),
          (.57335,-.22709), (.27410,-.07352), (.42478,-.22532))


def instance_products(ids, plan):
    if plan is None:
        counts = Counter()
        items = {}
        for pid in ids:
            counts[pid] += 1
            key = pid if counts[pid] == 1 else f"{pid}_{counts[pid]}"
            items[key] = pid
    else:
        if plan.get("fixed_instance_ids"):
            raise ValueError("부분 재계획 시 기존 물건의 배치를 items에 합쳐 전체 장면을 입력하세요")
        items = {}
        for row in plan["items"]:
            key = row["instance_id"]
            if not isinstance(key, str) or not key.strip() or key in items:
                raise ValueError(f"빈 ID 또는 중복 instance_id: {key!r}")
            items[key] = row["product_id"]
    if not items:
        raise ValueError("물품을 하나 이상 선택하세요")
    return items


@dataclass
class InitialPose:
    xyz: tuple
    quat: tuple = (1, 0, 0, 0)
    mass: float = .1


def table_poses(instances, products, table_z, box, box_pose, wall_m):
    # 물건은 축 정렬 상태에서 출발한다. 회전한 상자 외벽을 감싸는 영역도 비워 둔다.
    half = np.array([box["length"], box["width"]]) / 2000
    rotation = yaw_matrix(box_pose[3])[:2, :2]
    center = np.asarray(box_pose[:2]) + rotation @ half
    extent = np.abs(rotation) @ (half + wall_m)
    occupied = [(*center, *extent)]
    grid = [(x/1000,y/1000) for y in range(-290,101,25) for x in range(100,911,25)]
    poses = []
    for i, pid in enumerate(instances.values()):
        spec = products[pid]
        hx, hy = spec["length"]/2000, spec["width"]/2000
        for x,y in (*STARTS[i:], *STARTS[:i], *grid):
            if x-hx < .09 or x+hx > .935 or y-hy < -.32 or y+hy > .13:
                continue
            if all(abs(x-ox) >= hx+rx+.006 or abs(y-oy) >= hy+ry+.006
                   for ox,oy,rx,ry in occupied):
                occupied.append((x,y,hx,hy))
                poses.append(InitialPose((x,y,table_z+spec["height"]/2000+.002)))
                break
        else:
            raise ValueError(f"작업대에 {pid}의 시작 공간이 부족합니다")
    return poses


def xyz_vector(value):
    if isinstance(value, dict):
        value = [value[k] for k in ("x","y","z")]
    v = np.asarray(value, dtype=float)
    if v.shape != (3,) or not np.isfinite(v).all():
        raise ValueError("유한한 x, y, z 세 값이 필요합니다")
    return v


def yaw_matrix(yaw):
    c,s = math.cos(yaw),math.sin(yaw)
    return np.array([[c,-s,0],[s,c,0],[0,0,1]])


def plan_poses(plan, products, box_pose):
    origin = np.array(box_pose[:3])
    box_rotation = yaw_matrix(box_pose[3])
    poses = []
    for row in plan["items"]:
        spec = products[row["product_id"]]
        dims = np.array([spec[k] for k in ("length","width","height")])
        physical = dims.copy().astype(float)
        if spec["product_id"] == "P006":
            physical[:2] = [90,45*math.sqrt(3)]
        base = xyz_vector(row["place_center_mm"])/1000
        yaw = math.radians(float(row.get("yaw_in_box_deg",0)))
        tip = np.eye(3)
        if row.get("tipped"):
            # 계획 노드는 tipped 배치의 yaw를 0으로 보내므로 실제 수평 축 순서는
            # placed_size_mm에서 복구한다. 각도 부호가 없는 계획에는 +로컬축을 위로 둔다.
            axis = row["tip_axis"]
            if axis == "length":
                tip = np.array([[0,0,-1],[0,1,0],[1,0,0]])
            elif axis == "width":
                tip = np.array([[1,0,0],[0,0,-1],[0,1,0]])
            else:
                raise ValueError(f"지원하지 않는 tip_axis: {axis}")
            size = xyz_vector(row["placed_size_mm"])
            flat = abs(tip) @ dims
            yaw = 0.0
            if not np.allclose(size, flat, atol=.1):
                if not np.allclose(size,flat[[1,0,2]],atol=.1):
                    raise ValueError(f"placed_size_mm와 tip_axis가 일치하지 않습니다: {row['instance_id']}")
                yaw = math.pi/2
        weight = float(row.get("weight_g",0))
        if not math.isfinite(yaw) or not math.isfinite(weight) or weight < 0:
            raise ValueError("yaw_in_box_deg과 weight_g를 확인하세요")
        base[2] += (abs(tip[2]) @ physical)/2000
        rotation = box_rotation @ yaw_matrix(yaw) @ tip
        quat = np.empty(4)
        mujoco.mju_mat2Quat(quat, rotation.ravel())
        poses.append(InitialPose(tuple(origin+box_rotation@base),tuple(quat),
                                 weight/1000 if weight else .1))
    return poses


def bounds_in_box(model, data, key, box_pose):
    """Axis-aligned bounds of the actual collider in box coordinates, metres."""
    geom = model.geom(f"item_{key}_geom")
    to_box = yaw_matrix(box_pose[3]).T
    center = to_box @ (data.geom_xpos[geom.id] - box_pose[:3])
    rotation = to_box @ data.geom_xmat[geom.id].reshape(3, 3)
    kind = model.geom_type[geom.id]
    if kind == mujoco.mjtGeom.mjGEOM_MESH:
        mesh = model.mesh(model.geom_dataid[geom.id])
        vertices = model.mesh_vert[mesh.vertadr[0]:mesh.vertadr[0] + mesh.vertnum[0]]
        points = vertices @ rotation.T + center
        return points.min(axis=0), points.max(axis=0)
    if kind == mujoco.mjtGeom.mjGEOM_CYLINDER:
        half = (geom.size[0] * np.linalg.norm(rotation[:, :2], axis=1)
                + geom.size[1] * abs(rotation[:, 2]))
    else:
        half = abs(rotation) @ geom.size
    return center - half, center + half


def outside_box_mm(lower, upper, inner_m):
    """충돌 형상이 상자 안쪽 경계를 넘어간 최대 거리, 축별 mm."""
    return np.maximum(0, np.maximum(-lower, upper - inner_m)) * 1000
