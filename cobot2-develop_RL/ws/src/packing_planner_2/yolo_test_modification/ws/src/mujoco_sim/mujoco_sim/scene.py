"""MuJoCo 장면: M0609 + RG2 + 손목 RGB-D + 작업대 + 상자 3종 + 물건 (2026-12-01). ROS 없이 동작.

좌표: 로봇 BASE, m. 에셋은 ~/mujoco_ws/mujoco_project (cobot2_sim) 것. 상자 · 물건 크기는 계획 mongo_seed.json.
손목 카메라 자리 = robot.yaml Hand-Eye 값 그대로 → 인지 노드의 좌표 계산과 맞는다 (보정값 z_correction_mm 은 시뮬에서 0).
"""
from __future__ import annotations

import json
import math
import xml.etree.ElementTree as ET
from pathlib import Path

import numpy as np

TCP_M = 0.206                  # 플랜지 → 손끝 (robot.yaml tcp_offset_mm)
GRIPPER_SHIFT_M = 0.0276       # 이 모델은 닫았을 때 손끝이 233.6 mm → 실제 설정 206 mm 에 맞춰 그리퍼를 안쪽으로
TABLE_Z = 0.0345
WALL = 0.003
CAMERA = (640, 480, 606.0)     # 가로, 세로, fx = fy (px)
POOL = {"P001": 2, "P002": 2, "P003": 3, "P004": 2, "P005": 2, "P006": 2, "P007": 2}       # 물건 종류마다 미리 만들어 두는 개수
PARK_X = 3.0
FINGERS = ("rg2_left_inner_finger", "rg2_right_inner_finger")


def _v(values):
    return " ".join(f"{float(x):.9g}" for x in values)


def product_names():
    return [f"{p}_{k}" for p, n in POOL.items() for k in range(n)]


def build_xml(assets: Path, seed: Path, hand_eye_mm) -> tuple[str, dict, dict]:
    db = json.loads(Path(seed).read_text(encoding="utf-8"))
    products = {p["product_id"]: p for p in db["products"]}
    boxes = {b["box_id"]: b for b in db["boxes"]}
    root = ET.parse(assets / "robot.xml").getroot()
    root.find("compiler").set("meshdir", str(assets))
    root.find("compiler").set("texturedir", str(assets))
    option = root.find("option")
    option.set("timestep", "0.002")
    option.set("cone", "elliptic")
    option.set("impratio", "10")
    option.set("noslip_iterations", "3")
    vis = ET.SubElement(root, "visual")
    ET.SubElement(vis, "global", offwidth="1280", offheight="960")
    ET.SubElement(vis, "headlight", ambient=".35 .35 .35", diffuse=".25 .25 .25", specular="0 0 0")
    asset, world = root.find("asset"), root.find("worldbody")
    link6 = next(b for b in root.iter("body") if b.get("name") == "link_6")
    grippers = [b for b in link6.findall("body")]
    for b in grippers:                                    # 그리퍼를 플랜지 쪽으로 옮김
        p = [float(x) for x in (b.get("pos") or "0 0 0").split()]
        b.set("pos", _v((p[0], p[1], p[2] - GRIPPER_SHIFT_M)))
    for act in root.iter("position"):                     # RG2 힘: 물건을 쥘 만큼 (모델 기본값은 약함)
        if act.get("name") == "rg2":
            act.set("kp", "60")
            act.set("kv", "4")
            act.set("forcerange", "-8 8")
    for j in root.iter("joint"):
        if j.get("name", "").startswith("rg2"):
            j.set("armature", "0.002")
            j.set("damping", "0.2")
    for b in link6.iter("body"):
        if b.get("name") in FINGERS:
            for g in b.findall("geom"):
                if g.get("class") == "collision":
                    g.set("friction", "1.5 .15 .002")       # 회전 마찰 .05 -> .15: 키 큰 물건이 손가락 사이에서 돌지 않게 (2026-12-02)
                    g.set("condim", "4")
    # 카메라: link_6 → TCP → 카메라(광학, z 앞 · y 아래) → MuJoCo 카메라(-z 앞 · y 위)
    t = np.array(hand_eye_mm, dtype=float)
    r = t[:3, :3] @ np.diag([1.0, -1.0, -1.0])
    pos = np.array([0, 0, TCP_M]) + t[:3, 3] / 1000.0
    ET.SubElement(link6, "camera", name="wrist", pos=_v(pos), xyaxes=_v((*r[:, 0], *r[:, 1])),
                  fovy=f"{2 * math.degrees(math.atan(CAMERA[1] / 2 / CAMERA[2])):.6f}")
    ET.SubElement(asset, "mesh", name="d435_visual", file="d435_visual.stl")
    ET.SubElement(link6, "geom", name="camera_body", type="mesh", mesh="d435_visual", pos=_v(pos + [0, 0, -.004]),
                  rgba=".4 .4 .42 1", contype="0", conaffinity="0", mass="0", group="1")
    ET.SubElement(world, "light", pos=".4 -.3 1.6", dir="0 .1 -1", diffuse=".35 .35 .35", specular="0 0 0", castshadow="false")
    ET.SubElement(world, "light", pos=".4 .5 1.6", dir="0 -.2 -1", diffuse=".12 .12 .12", specular="0 0 0", castshadow="false")
    ET.SubElement(world, "geom", name="workbench", type="box", pos=_v((.34, 0, TABLE_Z - .02)), size=".6 .325 .02",
                  rgba=".62 .55 .46 1", friction=".8 .02 .001")
    from .layout import STATION_STOPPER        # 눕히기 멈춤턱 (2026-12-02, B): 앞면 x = STATION_STOPPER[0], 높이 5 mm
    ET.SubElement(world, "geom", name="stopper", type="box", size=".003 .07 .0025", rgba=".25 .25 .28 1",
                  pos=_v((STATION_STOPPER[0] / 1000 + .003, STATION_STOPPER[1] / 1000, TABLE_Z + .0025)), friction=".9 .02 .001")
    ET.SubElement(world, "geom", name="park", type="box", pos=_v((PARK_X, 0, -.02)), size="1.5 1.5 .02", rgba=".3 .3 .3 1")
    for pid in POOL:
        s = products[pid]
        stem = "oreo_pack" if pid == "P002" else f"products/{pid}"
        ET.SubElement(asset, "mesh", name=f"pack_{pid}", file=stem + ".obj", scale=_v([.045, .045, s["height"] / 2000] if pid == "P006" else [s[k] / 2000 for k in ("length", "width", "height")]))
        ET.SubElement(asset, "texture", name=f"photo_{pid}", type="2d", file=stem + ".png")
        ET.SubElement(asset, "material", name=f"print_{pid}", texture=f"photo_{pid}", specular=".08", shininess=".12")
    for name, stem in (("P006_hex", "P006_hex.obj"), ("P007_frustum", "P007_frustum.obj")):
        ET.SubElement(asset, "mesh", name=name, file=stem)
    # 무게: P001 ~ P003 은 온톨로지 값, P004 ~ P007 은 잰 값이 없어 가정 [확인 필요]
    weights = {"P001": .045, "P002": .110, "P003": .044, "P004": .20, "P005": .08, "P006": .09, "P007": .06}
    equality = root.find("equality")
    for i, key in enumerate(product_names()):
        pid = key.split("_")[0]
        s = products[pid]
        half = [s[k] / 2000 for k in ("length", "width", "height")]
        body = ET.SubElement(world, "body", name=f"item_{key}", pos=_v((PARK_X, -1 + .3 * i, half[2] + .001)))
        ET.SubElement(body, "freejoint", name=f"free_{key}")
        ET.SubElement(body, "geom", type="mesh", mesh=f"pack_{pid}", material=f"print_{pid}", contype="0", conaffinity="0", mass="0", group="1")
        shape = {"P004": {"type": "cylinder", "size": _v((half[0], half[2]))}, "P006": {"type": "mesh", "mesh": "P006_hex"},
                 "P007": {"type": "mesh", "mesh": "P007_frustum"}}.get(pid, {"type": "box", "size": _v(half)})
        # 육각기둥(초코비)은 모서리로 닿아 손가락 사이에서 돌며 빠짐 → 회전 마찰을 높임 (2026-12-02 확인 실행, 접촉은 두 geom 중 큰 값)
        ET.SubElement(body, "geom", name=f"geom_{key}", mass=str(weights[pid]), friction=".8 .30 .001" if pid in ("P004", "P006", "P007") else ".8 .02 .001",   # 원통 · 사다리꼴도 손가락 사이에서 돌지 않게 (2026-12-02)
                      condim="4", rgba=".5 .5 .5 0", group="3", **shape)
        ET.SubElement(equality, "weld", name=f"hold_{key}", body1="link_6", body2=f"item_{key}", active="false",
                      solref="0.01 1", solimp=".95 .99 .001")
    for n, (bid, s) in enumerate(boxes.items()):
        body = ET.SubElement(world, "body", name=f"box_{bid}", mocap="true", pos=_v((PARK_X, 2 + n, .5)))
        ln, w, h = (s[k] / 1000 for k in ("length", "width", "height"))
        parts = (("floor", (ln / 2, w / 2, -WALL / 2), (ln / 2 + WALL, w / 2 + WALL, WALL / 2)),
                 ("near", (-WALL / 2, w / 2, h / 2), (WALL / 2, w / 2 + WALL, h / 2)),
                 ("far", (ln + WALL / 2, w / 2, h / 2), (WALL / 2, w / 2 + WALL, h / 2)),
                 ("left", (ln / 2, -WALL / 2, h / 2), (ln / 2, WALL / 2, h / 2)),
                 ("right", (ln / 2, w + WALL / 2, h / 2), (ln / 2, WALL / 2, h / 2)))
        for name, p, size in parts:
            ET.SubElement(body, "geom", name=f"{bid}_{name}", type="box", pos=_v(p), size=_v(size), rgba=".64 .44 .24 1", friction=".8 .02 .001")
    ET.SubElement(world, "camera", name="overview", pos="1.35 -1.0 .95", xyaxes=".62 .78 0 -.36 .29 .89", fovy="45")
    return ET.tostring(root, encoding="unicode"), products, boxes
