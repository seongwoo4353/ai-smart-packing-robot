"""적재 강화학습 장면: 팀원 robot.xml (M0609 + RG2 실제 링크) + 작업대 + 상품 A(집을 것) + 상품 B(받침).

좌표: 로봇 BASE, m · rad (실제 Doosan base 와 같은 원점 · 축. posx 의 mm 는 /1000)
원본 assets/cobot2_sim/ 은 수정하지 않고, 빌드할 때만 아래 변경을 적용한다.
  - 팔 · 그리퍼 몸체 gravcomp="1" (원본은 매 스텝 qfrc_bias 를 넣는 방식 → mj_forward 2배 비용)
  - link_6 에 TCP site (플랜지 +z 206 mm, 축 = 플랜지 축 = Doosan TCP 축)
  - 접촉 옵션 impratio · elliptic cone · noslip (파지 미끄러짐 대책)
  - RG2 등식 구속 solref 단단하게 (쥘 때 링크가 모터와 따로 노는 문제 대책)
  - RG2 모터 kp 5→20 + 힘 상한 (폭 정확도, 쥐는 힘 ≤ 약 40N)
"""
from __future__ import annotations

import json
import xml.etree.ElementTree as ET

import numpy as np
from pathlib import Path

ASSETS = Path(__file__).resolve().parents[1] / "assets/cobot2_sim"
TABLE_Z = 0.0348                      # 작업대 윗면 (팀원 환경 실측값)
TCP_Z = 0.206                         # 플랜지 → 손끝 (TP GripperDA_v1)
# 팀원 환경의 실측 홈 위치 (작업대 홈 중심, m)
STARTS = ((0.42649, -0.07447), (0.27478, -0.21837), (0.57426, -0.07599),
          (0.57335, -0.22709), (0.27410, -0.07352), (0.42478, -0.22532))
PRODUCT_MASS = 0.1                    # DB weight 가 비어 있음 → 팀원 환경과 같은 임시값 [kg]
# 물품 무게 (kg): 원격 MongoDB AI_Smart_Packing_Robot.Product.weight (g) 를 2026-12-01 읽어 옮김.
# 학습 중 DB 에 접속하지 않으려고 값으로 저장. DB 값이 바뀌면 다시 읽어 고칠 것.
# P001 빼빼로는 DB 값 1 g (입력 오류로 보임) + 사용자 결정으로 v4 에서 제외.
MASS_KG = {"P002": 0.100, "P003": 0.048, "P004": 0.225, "P005": 0.050, "P006": 0.020, "P007": 0.045}
PRODUCT_FRICTION = "0.8 0.02 0.001"
GRIP_EQ_SOLREF = "0.004 1"            # 시간상수 ≥ 2 × timestep(0.001) 이어야 안정
GRIP_KP = 20                          # 원본 5 → 70mm 명령에 71.2mm (못 미침), 20 → 70.02mm
GRIP_TORQUE_MAX = 2.7                 # 관절 토크 상한 (Nm). 실험: 1.0→약16N, 2.0→약29N (한쪽 손가락 힘)


def load_products() -> dict:
    db = json.loads((ASSETS / "mongo_seed.json").read_text(encoding="utf-8"))
    return {p["product_id"]: p for p in db["products"]}


def size_m(spec: dict) -> tuple[float, float, float]:
    """DB (length, width, height) mm → m."""
    return tuple(spec[k] / 1000.0 for k in ("length", "width", "height"))


def _vec(v) -> str:
    return " ".join(f"{float(x):.9g}" for x in v)


CYLINDERS = {"P004"}                  # DB shape 가 비어 있음 → 팀원 환경과 같이 P004(다이제) 만 원기둥
MESH_ITEMS = {"P006": "P006_hex", "P007": "P007_frustum"}   # 팀원 메시 (m 단위, 중심 원점, z 위)
# 초코비: 모서리 방향(x) 90mm · 면 사이(y) 77.9mm / 초코픽: 아래 Ø39 · 위 Ø65 (좁은 바닥으로 섬)


def _add_item(world, name, size, xy, yaw, z_bottom, rgba, cylinder=False, mass=PRODUCT_MASS):
    l, w, h = size
    import math
    body = ET.SubElement(world, "body", name=name, pos=_vec((xy[0], xy[1], z_bottom + h / 2)),
                         quat=_vec((math.cos(yaw / 2), 0, 0, math.sin(yaw / 2))))
    ET.SubElement(body, "freejoint", name=f"{name}_free")
    shape = (dict(type="cylinder", size=_vec((w / 2, h / 2))) if cylinder
             else dict(type="box", size=_vec((l / 2, w / 2, h / 2))))
    ET.SubElement(body, "geom", name=f"{name}_geom", **shape,
                  mass=str(mass), friction=PRODUCT_FRICTION, condim="4", rgba=rgba)
    ET.SubElement(body, "site", name=f"{name}_center", size="0.004", rgba="1 1 0 1")


def _base_root():
    """로봇(팀원 robot.xml + 변경) · 바닥 · 작업대 · 조명. (root, worldbody) 반환."""
    root = ET.parse(ASSETS / "robot.xml").getroot()
    root.find("compiler").set("meshdir", str(ASSETS))

    for b in root.find("worldbody").iter("body"):
        b.set("gravcomp", "1")
    link6 = next(b for b in root.iter("body") if b.get("name") == "link_6")
    ET.SubElement(link6, "site", name="tcp", pos=f"0 0 {TCP_Z}", size="0.005", rgba="1 0 0 1")
    # 파지 미끄러짐 대책 (check_scene 비교: 기본 27.6mm → 0.4mm, 속도 차이 거의 없음)
    opt = root.find("option")
    opt.set("impratio", "10")
    opt.set("cone", "elliptic")
    opt.set("noslip_iterations", "3")
    # RG2 손가락 6개 연결(등식 구속)을 단단하게: 원본 0.02 는 물건을 쥐면 링크가 최대 0.08rad 어긋남
    for eq in root.find("equality").findall("joint"):
        eq.set("solref", GRIP_EQ_SOLREF)
    # RG2 모터: 세게(정확한 폭) + 힘 상한(쥐는 힘 ≤ 약 40N = 실제 RG2 최대). grip_sweep 실험으로 결정
    rg2 = next(a for a in root.find("actuator") if a.get("name") == "rg2")
    rg2.set("kp", str(GRIP_KP))
    rg2.set("forcelimited", "true")
    rg2.set("forcerange", f"{-GRIP_TORQUE_MAX} {GRIP_TORQUE_MAX}")

    vis = ET.SubElement(root, "visual")
    ET.SubElement(vis, "global", offwidth="1024", offheight="768")
    world = root.find("worldbody")
    ET.SubElement(world, "light", pos=".35 -.2 1.2", dir="0 0 -1", diffuse=".9 .9 .9")
    ET.SubElement(world, "geom", name="floor", type="plane", size="2 2 .1", rgba=".3 .3 .3 1")
    ET.SubElement(world, "geom", name="workbench", type="box", pos=_vec((.34, 0, TABLE_Z - .02)),
                  size=".6 .325 .02", rgba=".76 .66 .51 1", friction=PRODUCT_FRICTION)
    return root, world


def build_scene(a_id="P002", b_id="P002", a_xy=STARTS[0], b_xy=STARTS[1], a_yaw=0.0, b_yaw=0.0):
    """장면 XML 문자열. 상품 A · B 는 자유 물체(freejoint), 작업대 위 2 mm 에서 시작.
    b_id=None 이면 상품 B 없이 A 만 (들기 과제)."""
    products = load_products()
    root, world = _base_root()
    _add_item(world, "item_A", size_m(products[a_id]), a_xy, a_yaw, TABLE_Z + .002, ".09 .22 .72 1",
              cylinder=a_id in CYLINDERS, mass=MASS_KG.get(a_id, PRODUCT_MASS))
    specs = {"A": products[a_id]}
    if b_id is not None:
        _add_item(world, "item_B", size_m(products[b_id]), b_xy, b_yaw, TABLE_Z + .002, ".18 .67 .13 1",
                  cylinder=b_id in CYLINDERS, mass=MASS_KG.get(b_id, PRODUCT_MASS))
        specs["B"] = products[b_id]
    ET.indent(root)
    return ET.tostring(root, encoding="unicode"), specs


# ---------------------------------------------------------------------------
# v4: 여러 물품 잡기 장면 — 한 모델에 물품을 모두 넣고, 안 쓰는 물품은 작업대 밖 바닥에 세워 둠.
# 매 판 고른 물품만 place_item() 으로 작업대 위 무작위 위치 · 방향에 옮김 (모델 재생성 없음 → 빠름).
GRASP_PRODUCTS = ("P002", "P003", "P004", "P005", "P006", "P007")
VIEW_CENTER = (0.52, -0.16, 0.10)     # 보기 카메라가 보는 곳 (관찰 자세에서 보이는 작업대 영역 가운데)
ITEM_COLORS = {"P002": ".09 .22 .72 1", "P003": ".86 .3 .5 1", "P004": ".80 .62 .35 1",
               "P005": ".45 .28 .12 1", "P006": ".18 .67 .13 1", "P007": ".72 .08 .14 1"}


def park_xy(i):
    """i 번째 물품 대기 위치 (작업대 밖 바닥, y = 0.8 m 줄)."""
    return (-0.6 + 0.25 * i, 0.8)


def build_grasp_scene(product_ids=GRASP_PRODUCTS):
    """v4 장면 XML. 물품 body 이름 item_<ID>, geom item_<ID>_geom, 자유 관절 item_<ID>_free.
    손목 힘/토크 센서: wrist_force · wrist_torque (link_6 플랜지 site, 플랜지 좌표계)."""
    products = load_products()
    root, world = _base_root()
    asset = root.find("asset")
    for pid, mesh in MESH_ITEMS.items():
        if pid in product_ids:
            ET.SubElement(asset, "mesh", name=mesh, file=f"{mesh}.obj")
    link6 = next(b for b in root.iter("body") if b.get("name") == "link_6")
    ET.SubElement(link6, "site", name="ft_site", pos="0 0 0", size="0.004", rgba="0 1 1 1")
    sensor = root.find("sensor")
    if sensor is None:
        sensor = ET.SubElement(root, "sensor")
    ET.SubElement(sensor, "force", name="wrist_force", site="ft_site")
    ET.SubElement(sensor, "torque", name="wrist_torque", site="ft_site")
    # 보기용 고정 카메라 (MuJoCo 창에서 ] / [ 로 전환, Esc = 자유 시점). 학습에는 영향 없음
    import math
    center, az, el, dist = np.array(VIEW_CENTER), math.radians(135), math.radians(-25), 1.0
    fwd = np.array([math.cos(el) * math.cos(az), math.cos(el) * math.sin(az), math.sin(el)])
    right = np.cross(fwd, [0, 0, 1]); right /= np.linalg.norm(right)
    up = np.cross(right, fwd)
    ET.SubElement(world, "camera", name="overview", pos=_vec(center - dist * fwd),
                  xyaxes=_vec([*right, *up]), fovy="50")
    # follow: 손끝(TCP) 을 따라 봄. link_6 을 따라가면 손가락 끝이 화면 아래로 잘려서 TCP 위치에 빈 몸체를 둠
    link6 = next(b for b in root.iter("body") if b.get("name") == "link_6")
    ET.SubElement(link6, "body", name="tcp_marker", pos=f"0 0 {TCP_Z}")
    ET.SubElement(world, "camera", name="follow", mode="targetbody", target="tcp_marker",
                  pos=_vec(center + np.array([0.05, -0.45, 0.10])), fovy="45")
    com_file = ASSETS.parent / "product_com.json"
    com = json.loads(com_file.read_text(encoding="utf-8")) if com_file.exists() else {}
    specs = {}
    for i, pid in enumerate(product_ids):
        l, w, h = size_m(products[pid])
        x, y = park_xy(i)
        body = ET.SubElement(world, "body", name=f"item_{pid}", pos=_vec((x, y, h / 2 + 0.002)))
        ET.SubElement(body, "freejoint", name=f"item_{pid}_free")
        if pid in MESH_ITEMS:
            shape = dict(type="mesh", mesh=MESH_ITEMS[pid])
        elif pid in CYLINDERS:
            shape = dict(type="cylinder", size=_vec((w / 2, h / 2)))
        else:
            shape = dict(type="box", size=_vec((l / 2, w / 2, h / 2)))
        # 무게중심 · 관성: tools/compute_com.py 결과(assets/product_com.json) 를 직접 넣음 (사용자 결정).
        #   없으면 MuJoCo 가 모양 · 질량으로 자동 계산 (밀도 균일 가정, 결과는 같음)
        mass = MASS_KG.get(pid, PRODUCT_MASS)
        geom_mass = {"mass": str(mass)}
        if pid in com:
            c = com[pid]
            ET.SubElement(body, "inertial", pos=_vec(c["com_m"]), mass=str(mass), fullinertia=_vec(c["fullinertia"]))
            geom_mass = {}
        # priority=1: 접촉 마찰에 물품 값이 쓰임 (기본은 둘 중 큰 값 → 패드 1.0 이 늘 이겨 마찰 무작위화가 안 먹힘)
        ET.SubElement(body, "geom", name=f"item_{pid}_geom", **shape, **geom_mass,
                      friction=PRODUCT_FRICTION, condim="4", priority="1", rgba=ITEM_COLORS.get(pid, ".5 .5 .5 1"))
        ET.SubElement(body, "site", name=f"item_{pid}_center", size="0.004", rgba="1 1 0 1")
        specs[pid] = products[pid]
    ET.indent(root)
    return ET.tostring(root, encoding="unicode"), specs


def place_item(m, d, pid, x, y, yaw, z_gap=0.002):
    """물품을 작업대 위 (x, y) · 방향 yaw 로 세워 놓음 (자유 관절 qpos 직접 설정, 속도 0). mj_forward 는 호출 측에서."""
    import math
    h = load_products()[pid]["height"] / 1000.0
    adr = m.joint(f"item_{pid}_free").qposadr[0]
    vadr = m.joint(f"item_{pid}_free").dofadr[0]
    d.qpos[adr:adr + 7] = [x, y, TABLE_Z + h / 2 + z_gap, math.cos(yaw / 2), 0, 0, math.sin(yaw / 2)]
    d.qvel[vadr:vadr + 6] = 0


def park_all(m, d, product_ids=GRASP_PRODUCTS):
    """모든 물품을 대기 위치(작업대 밖 바닥)로."""
    import math
    for i, pid in enumerate(product_ids):
        h = load_products()[pid]["height"] / 1000.0
        adr = m.joint(f"item_{pid}_free").qposadr[0]
        vadr = m.joint(f"item_{pid}_free").dofadr[0]
        x, y = park_xy(i)
        d.qpos[adr:adr + 7] = [x, y, h / 2 + 0.002, 1, 0, 0, 0]
        d.qvel[vadr:vadr + 6] = 0
