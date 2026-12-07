#!/usr/bin/env python3
"""실물 로봇(M0609 + RG2 + D435i): 관찰 자세에서 YOLO 인식 → 학습한 v6 강화학습 정책으로 집기.

흐름
  ① 관찰 자세 (robot.yaml observe_posx). 이미 그 자세면 안 움직임
  ② YOLO(~/Downloads/best.pt) 인식: 화면 안에 다 보이고 10프레임 같으면 확정
     → 종류 · 중심 · 길이 방향 · 윗면 높이 (핸드-아이 보정 + z 보정 31mm) 출력 → Enter 로 집기 시작
  ③ 시뮬과 같은 규칙 이동: 그리퍼 최대로 열기 → 물품 길이 중 무작위 지점 10cm 위 → 열린 손끝이 윗면 3cm 위까지 하강
  ④ 강화학습 정책이 매 스텝 [앞뒤, 위아래, 그리퍼 폭] 결정 → 잡고 5cm 들어 45스텝 유지하면 성공
  ⑤ 든 채로 멈춤 → 내려놓을지 물음

시뮬과 다른 점
  - 정책 1스텝 = movel 1번 + (그리퍼 명령이 바뀌면) 그리퍼 끝날 때까지 기다림 → 순서대로 움직여 시뮬보다 느림
  - 손끝 높이: 실물 RG2 식 (닫힘 206mm). 시뮬 손가락은 약 24mm 더 김
  - 잡힘 판정: RG2 잡힘 감지 + 손끝이 물품 윗면 5mm 아래 + 폭 ≤ 물품 폭 + 3mm
  - RG2 는 힘 제어: 정책이 좁게 닫으라 해도 --force(N) 에서 멈춤

실행 (sodreal + realsense 켠 뒤)
  source ~/yolo_venv/bin/activate
  cd ~/project/cobot2/ws/src/rl_stack
  python3 real/run_policy_real.py --step      # 첫 시험: 정책 스텝마다 Enter
  python3 real/run_policy_real.py             # 연속
⚠ 첫 시험은 비상정지 버튼을 손에 쥐고.
"""
from __future__ import annotations

import argparse
import contextlib
import io
import json
import math
import os
import sys
import time
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
RL_STACK = HERE.parent
PROJECT = RL_STACK.parent
sys.path.insert(0, str(RL_STACK))
from real.policy_numpy import NumpyPolicy  # noqa: E402  (numpy 만 씀)

# ---- 시뮬 envs/grasp_env.py · sim/* 와 같아야 하는 값 (mujoco 없이 쓰려고 복사) --------------------------
GRASP_PRODUCTS = ("P002", "P003", "P004", "P005", "P006", "P007")      # State 물품 칸 순서 (sim/scene.py)
MASS_KG = {"P002": 0.100, "P003": 0.048, "P004": 0.225, "P005": 0.050, "P006": 0.020, "P007": 0.045}
NAMES = {"P002": "오레오", "P003": "아이셔츄", "P004": "다이제", "P005": "초코송이", "P006": "초코비", "P007": "초코픽"}
TRAIN_PRODUCTS = ("P002", "P004", "P005", "P006", "P007")
HEX_FLATS, FRUSTUM_TOP, FRUSTUM_BOTTOM = 0.0779, 0.065, 0.039
START_SPAN = 0.4            # 시작 지점: 중심 ± 0.4 × 길이
START_TIP_ABOVE = 0.030     # 시작: 열린 손끝이 윗면 3cm 위
APPROACH_SAFE_ABOVE = 0.10  # 시작 지점 10cm 위까지 movejx
SPAN = 0.5                  # 앞뒤 이동 범위 ± 0.5 × 길이
MOVE_STEP = 0.008           # 앞뒤 한 스텝 최대 (m)
MAX_DPOS = 0.008            # 위아래 한 스텝 최대 (m)
CONTROL_HZ = 15
TIP_TABLE_CLEAR = 0.003     # 손끝 최소 높이 (작업대 위)
Z_ABOVE_GRASPED = 0.150     # 잡은 뒤 천장 (v5/v6)
LIFT_TARGET = 0.050         # v6 목표 높이
TARGET_TOL = 0.010
HOLD_STEPS = 45
MAX_STEPS = 200
GRASP_MIN_DEPTH = 0.005
MAX_FAILS = 3
ATTEMPT_CLOSE_MM, ATTEMPT_OPEN_MM = 1.0, 10.0
TCP_Z = 0.206               # 플랜지 → TCP (실물 GripperDA_v1 = 닫힌 손끝)
W_OPEN_MM = float(json.loads((RL_STACK / "assets/rg2_calib.json").read_text())["gap_mm"][0])   # 시뮬 최대 열림 104.1
SEED_JSON = RL_STACK / "assets/cobot2_sim/mongo_seed.json"

# ---- 실물 ---------------------------------------------------------------------------------------------
ROBOT_ID, ROBOT_MODEL = "dsr01", "m0609"
JHOME = [0.0, 0.0, 90.0, 0.0, 90.0, 0.0]
OBSERVE_POSX = [568.2, -108.3, 287.6, 180.0, 180.0, 0.0]     # 팀 robot.yaml camera_scan.observe_posx
Z_CORRECTION_MM = 31.0      # 팀 robot.yaml vision.z_correction_mm (카메라로 잰 높이 + 이 값)
TABLE_Z_MM = 34.5           # 팀 robot.yaml 작업대 높이 (인식 확인용)
CALIB = PROJECT / "test/common/T_gripper2camera.npy"
GRIPPER = ("rg2", "192.168.1.1", "502")
YOLO_DEFAULT = Path.home() / "Downloads/best.pt"
YOLO_TO_PID = {"OREO_original": "P002", "Diget": "P004", "chocoss": "P005", "chocob": "P006", "chocopick": "P007"}
CONF_MIN, EDGE_MARGIN_PX, STABLE_N = 0.6, 10, 10
WS_XY = ((150.0, 800.0), (-450.0, 300.0))                    # 시뮬 작업 공간 x, y (mm)
MOVEJ_VEL, MOVEJ_ACC = 30, 30                                # 큰 이동 (deg/s)
STEP_VEL, STEP_ACC = 60.0, 200.0                             # 정책 스텝 movel (mm/s, mm/s²)


# =========================================================== 기하 (numpy 만)
def zyz_to_R(a, b, c):
    """Doosan posx 자세 (A, B, C) rad → Rz(A) Ry(B) Rz(C)."""
    def rz(t): return np.array([[math.cos(t), -math.sin(t), 0], [math.sin(t), math.cos(t), 0], [0, 0, 1]])
    def ry(t): return np.array([[math.cos(t), 0, math.sin(t)], [0, 1, 0], [-math.sin(t), 0, math.cos(t)]])
    return rz(a) @ ry(b) @ rz(c)


def tcp_yaw(R):
    """아래를 보는 TCP 의 yaw = TCP x 축(손가락이 닫히는 축)의 베이스 평면 방향 (sim/tcp_controller.tcp_yaw)."""
    return math.atan2(R[1, 0], R[0, 0])


def down_orient_deg(yaw, c_now_deg):
    """TCP x 가 yaw 방향이고 아래를 보는 posx 자세 [A, B, C] (deg).
    Rz(A) Ry(180) Rz(C) 의 수평 방향은 A − C − 180 → A = 180 고정 (관찰 자세와 같음), C = −yaw.
    손가락은 앞뒤 대칭 → C 와 C ± 180 중 지금 C 에 가까운 쪽."""
    c = -math.degrees(yaw)
    c = c_now_deg + ((c - c_now_deg + 180.0) % 360.0 - 180.0)
    if abs(c - c_now_deg) > 90.0:
        c -= math.copysign(180.0, c - c_now_deg)
    return [180.0, 180.0, c]


def real_tip_len_m(w_mm):
    """실물 RG2: 플랜지 → 손끝 (m). OnRobot 매뉴얼 식 (tools/calib_rg2.manual_tip_len), 닫힘 206mm."""
    h = lambda x: math.sqrt(55 ** 2 - ((min(max(x, 0.0), 110.0) - 4.6) / 2) ** 2)
    return (206.0 + h(w_mm) - h(0.0)) / 1000.0


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


# =========================================================== 정책 입력 · 단계 (시뮬 GraspEnv v6 와 같은 계산)
class Episode:
    """한 판의 인식값 + 진행 상태. obs() = GraspEnv(version='v6')._obs 와 같은 26칸."""

    def __init__(self, pid, spec, center_m, yaw, top_m, tip_len_fn=real_tip_len_m):
        self.pid = pid
        self.p_size = np.array([spec["length"], spec["width"], spec["height"]], dtype=float) / 1000.0
        self.p_center = np.asarray(center_m, dtype=float)
        self.p_yaw = wrap(yaw)
        self.p_axis = np.array([math.cos(self.p_yaw), math.sin(self.p_yaw)])
        self.p_perp = np.array([-math.sin(self.p_yaw), math.cos(self.p_yaw)])
        self.p_top = float(top_m)
        self.table_z = self.p_top - self.p_size[2]
        self.db_mass = MASS_KG[pid]
        self.tip_len = tip_len_fn
        self.lift_target = LIFT_TARGET
        depth = min(0.030, self.p_size[2] - 0.004)
        self.tip_goal = self.p_top - depth
        # 진행 상태
        self.stage, self.hold, self.t, self.lost, self.grasp_steps = 0, 0, 0, 0, 0
        self.tcp_z_grasp, self.first_z = None, None
        self.fails, self.in_attempt, self.need_open = 0, False, False
        self.prev_action = np.zeros(3, dtype=np.float32)
        self.vz = 0.0

    def contact_width(self, depth_m):
        if self.pid == "P007":
            return FRUSTUM_TOP - (FRUSTUM_TOP - FRUSTUM_BOTTOM) * float(np.clip(depth_m / self.p_size[2], 0, 1))
        if self.pid == "P006":
            return HEX_FLATS
        return float(self.p_size[1])

    def tip_z(self, tcp_z, w_mm):
        return tcp_z - (self.tip_len(w_mm) - TCP_Z)

    def grasp_ok(self, gripped_flag, tcp_z, w_mm):
        """실물 '잡힘' = RG2 잡힘 감지 + 손끝이 물품 윗면 5mm 아래 + 폭 ≤ 물품 폭 + 3mm.
        윗면은 잡은 뒤엔 같이 올라감 (처음 윗면 + 잡은 뒤 TCP 상승) — 시뮬도 물품의 지금 윗면 기준."""
        top = self.p_top + (max(0.0, tcp_z - self.first_z) if (self.grasp_steps > 0 or self.stage >= 1) and self.first_z is not None else 0.0)
        tip = self.tip_z(tcp_z, w_mm)
        return bool(gripped_flag and tip <= top - GRASP_MIN_DEPTH
                    and w_mm <= 1000 * self.contact_width(max(top - tip, 0.0)) + 3.0)

    def remain(self, tcp_z):
        if self.tcp_z_grasp is None:
            return -self.lift_target
        return float(np.clip(tcp_z - self.tcp_z_grasp - self.lift_target, -0.15, 0.15))

    def obs(self, tcp_m, yaw_tcp, width_mm, grasped):
        tip = self.tip_z(float(tcp_m[2]), width_mm)
        rel = np.asarray(tcp_m[:2], dtype=float) - self.p_center
        dyaw = yaw_tcp - (self.p_yaw + math.pi / 2)
        onehot = [1.0 if p == self.pid else 0.0 for p in GRASP_PRODUCTS]
        return np.array([
            *onehot,
            *(self.p_size / 0.25),
            self.db_mass / 0.3,
            (tip - self.p_top) / 0.1,
            self.vz / 0.12,
            float(rel @ self.p_axis) / (0.5 * self.p_size[0]),
            float(rel @ self.p_perp) / 0.05,
            math.sin(2 * dyaw), math.cos(2 * dyaw),
            width_mm / 110.0,
            np.clip((width_mm / 1000 - self.p_size[1]) / 0.020, -2, 2),
            float(grasped),
            float(self.stage >= 2),
            self.hold / HOLD_STEPS,
            *self.prev_action,
            self.fails / MAX_FAILS,
            self.remain(float(tcp_m[2])) / 0.05,
        ], dtype=np.float32)

    def update(self, tcp_z, width_mm, grasped, target_w):
        """스텝 뒤 단계 · 유지 · 실패 갱신 (GraspEnv.step 의 판정과 같은 순서). → (끝남, 결과 글)."""
        self.t += 1
        lift = 0.0 if self.tcp_z_grasp is None else tcp_z - self.tcp_z_grasp
        lost_before_lift = False
        if self.stage == 0:
            if grasped:
                self.grasp_steps += 1
                if self.grasp_steps == 1:
                    self.first_z = tcp_z
                if self.grasp_steps >= 3:
                    self.tcp_z_grasp, self.stage = self.first_z, 1
                    print("   → 잡음 (1단계: 들기)")
            else:
                self.grasp_steps = 0
        lift = 0.0 if self.tcp_z_grasp is None else tcp_z - self.tcp_z_grasp
        if self.stage == 1 and grasped and lift >= self.lift_target - TARGET_TOL:
            self.stage = 2
            print("   → 목표 높이 도달 (2단계: 유지)")
        if self.stage == 2:
            in_band = abs(lift - self.lift_target) <= TARGET_TOL
            self.hold = self.hold + 1 if (grasped and in_band) else 0
            if self.hold >= HOLD_STEPS:
                return True, "성공 (목표 5cm ± 1cm 에서 45 스텝 유지)"
        if self.stage >= 1:
            self.lost = 0 if grasped else self.lost + 1
            if self.stage == 2 and self.lost >= 3:
                return True, "실패: 들고 있다가 놓침"
            if self.stage == 1 and self.lost >= 5 and lift > 0.005:
                return True, "실패: 드는 중 놓침"
            if self.stage == 1 and self.lost >= 5:
                lost_before_lift = True
                self.stage, self.grasp_steps, self.tcp_z_grasp = 0, 0, None
                print("   → 들기 전에 놓침 (다시 0단계)")
        failed = lost_before_lift
        tip = self.tip_z(tcp_z, width_mm)
        w_item = 1000 * self.contact_width(max(self.p_top - tip, 0.0))
        if self.stage == 0:
            if self.need_open:
                self.need_open = target_w < w_item + ATTEMPT_OPEN_MM
            elif not self.in_attempt and target_w <= w_item - ATTEMPT_CLOSE_MM:
                self.in_attempt = True
            elif self.in_attempt and target_w >= w_item + ATTEMPT_OPEN_MM:
                self.in_attempt, failed = False, True
        else:
            self.in_attempt = False
        if failed:
            self.fails += 1
            self.in_attempt, self.need_open = False, True
            print(f"   → 잡기 시도 실패 {self.fails}/{MAX_FAILS}")
            if self.fails >= MAX_FAILS:
                return True, "실패: 잡기 시도 3번 실패 (포기)"
        if self.t >= MAX_STEPS:
            return True, "실패: 200 스텝 시간 초과"
        return False, ""


def action_to_width(a_grip):
    return (float(a_grip) + 1.0) / 2.0 * W_OPEN_MM


# =========================================================== 인식 (observe_pick.py 와 같은 계산, scipy 없이)
def posx_to_matrix(pos):
    x, y, z, a, b, c = pos[:6]
    T = np.eye(4)
    T[:3, :3] = zyz_to_R(math.radians(a), math.radians(b), math.radians(c))
    T[:3, 3] = [x, y, z]
    return T


def pixel_to_base(u, v, depth_mm, intr, posx, g2c):
    cam = np.array([(u - intr["ppx"]) * depth_mm / intr["fx"], (v - intr["ppy"]) * depth_mm / intr["fy"], depth_mm, 1.0])
    return (posx_to_matrix(posx) @ g2c @ cam)[:3]


def median_depth(depth, u, v, win=5):
    h, w = depth.shape[:2]
    if not (0 <= u < w and 0 <= v < h):
        return None
    patch = depth[max(0, v - win):min(h, v + win + 1), max(0, u - win):min(w, u + win + 1)]
    valid = patch[patch > 0]
    return float(np.median(valid)) if valid.size else None


def yolo_detections(result, shape):
    import cv2
    h, w = shape[:2]
    out = []
    polys = result.masks.xy if result.masks is not None else [None] * len(result.boxes)
    for box, poly in zip(result.boxes, polys):
        conf = float(box.conf[0])
        name = result.names[int(box.cls[0])]
        if conf < CONF_MIN or name not in YOLO_TO_PID:
            continue
        x1, y1, x2, y2 = (float(v) for v in box.xyxy[0])
        full = x1 > EDGE_MARGIN_PX and y1 > EDGE_MARGIN_PX and x2 < w - EDGE_MARGIN_PX and y2 < h - EDGE_MARGIN_PX
        if poly is not None and len(poly) >= 5:
            (cx, cy), (rw, rh), ang = cv2.minAreaRect(poly.astype(np.float32))
            a = math.radians(ang if rw >= rh else ang + 90)
            axis, half, short_half = (math.cos(a), math.sin(a)), max(rw, rh) / 2, min(rw, rh) / 2
        else:
            cx, cy, bw, bh = (x1 + x2) / 2, (y1 + y2) / 2, x2 - x1, y2 - y1
            axis, half, short_half = ((1.0, 0.0), bw / 2, bh / 2) if bw >= bh else ((0.0, 1.0), bh / 2, bw / 2)
        out.append(dict(name=name, pid=YOLO_TO_PID[name], conf=conf, center=(cx, cy), axis=axis,
                        half=half, short_half=short_half, full=full))
    return out


def measure(det, depth, intr, posx, g2c, spec, z_corr):
    """→ (중심 xy mm, 윗면 z mm, DB length 방향 yaw rad, [화면 긴 변, 짧은 변] mm, 설명) 또는 None."""
    cx, cy = det["center"]
    d = median_depth(depth, int(round(cx)), int(round(cy)))
    if d is None:
        return None
    c = pixel_to_base(cx, cy, d, intr, posx, g2c)
    ax, ay = det["axis"]
    p = pixel_to_base(cx + ax * max(det["half"] * 0.6, 5.0), cy + ay * max(det["half"] * 0.6, 5.0), d, intr, posx, g2c)
    yaw = math.atan2(p[1] - c[1], p[0] - c[0])

    def span(dx, dy, hh):
        a = pixel_to_base(cx - dx * hh, cy - dy * hh, d, intr, posx, g2c)
        b = pixel_to_base(cx + dx * hh, cy + dy * hh, d, intr, posx, g2c)
        return float(np.linalg.norm(b[:2] - a[:2]))
    m_long, m_short = span(ax, ay, det["half"]), span(-ay, ax, det["short_half"])
    L, W = spec["length"], spec["width"]
    note = "화면 긴 변 = DB length"
    if abs(m_long - W) + abs(m_short - L) < abs(m_long - L) + abs(m_short - W):     # observe_pick.match_db_axes
        yaw += math.pi / 2
        note = "화면 짧은 변 = DB length (90° 바꿈)"
    return c[:2], float(c[2] + z_corr), wrap(yaw), (m_long, m_short), note


# =========================================================== 실물 장치
class Hardware:
    def __init__(self, args):
        import rclpy
        import DR_init
        # 클래스 안에서 DR_init.__dsr__xxx 로 쓰면 파이썬이 이름을 _Hardware__dsr__xxx 로 바꿈 → setattr 로 정확한 이름에
        setattr(DR_init, "__dsr__id", ROBOT_ID)
        setattr(DR_init, "__dsr__model", ROBOT_MODEL)
        rclpy.init()
        self.rclpy = rclpy
        self.node = rclpy.create_node("rl_policy_real", namespace=ROBOT_ID)
        setattr(DR_init, "__dsr__node", self.node)
        from DSR_ROBOT2 import (DR_BASE, get_current_posx, get_current_solution_space, movej, movejx, movel,
                                mwait)
        from DR_common2 import posj, posx
        self.DR_BASE, self.get_posx_raw, self.sol_now = DR_BASE, get_current_posx, get_current_solution_space
        self._movej, self._movejx, self._movel, self.mwait, self.posj, self.posx = movej, movejx, movel, mwait, posj, posx
        sys.path.insert(0, str(PROJECT / "test"))
        from common.onrobot import RG
        self.rg = RG(*GRIPPER)
        try:
            self.rg.get_width()
        except Exception as e:
            raise RuntimeError(f"그리퍼 연결 실패 → 유선 IP · 케이블 확인 ({e})")
        self.force = int(round(min(max(args.force, 3.0), 40.0) * 10))
        self.last_w_cmd = None
        self.cam = None

    # ---- 로봇 ----
    def get_posx(self):
        return [float(v) for v in self.get_posx_raw(self.DR_BASE)[0][:6]]

    def tcp(self):
        """→ (TCP 위치 m, TCP yaw rad, posx)."""
        p = self.get_posx()
        R = zyz_to_R(*(math.radians(v) for v in p[3:6]))
        return np.array(p[:3]) / 1000.0, tcp_yaw(R), p

    def movej(self, q):
        self._movej(self.posj(q), vel=MOVEJ_VEL, acc=MOVEJ_ACC)
        self.mwait()

    def movejx(self, target):
        self._movejx(self.posx(list(target)), vel=MOVEJ_VEL, acc=MOVEJ_ACC, ref=self.DR_BASE, sol=self.sol_now())
        self.mwait()

    def movel(self, target, vel=STEP_VEL, acc=STEP_ACC):
        self._movel(self.posx(list(target)), vel=[vel, 30.0], acc=[acc, 60.0], ref=self.DR_BASE)
        self.mwait()

    # ---- 그리퍼 ----
    def _status(self):
        with contextlib.redirect_stdout(io.StringIO()):        # onrobot.get_status 의 출력 숨김
            return self.rg.get_status()

    def width(self):
        return float(self.rg.get_width())

    def gripped(self):
        return bool(self._status()[1])

    def grip(self, w_mm, wait=True, timeout=2.0):
        w = int(round(min(max(w_mm, 0.0), 110.0) * 10))
        with contextlib.redirect_stdout(io.StringIO()):
            self.rg.move_gripper(w, self.force)
        self.last_w_cmd = w_mm
        if wait:
            end = time.monotonic() + timeout
            time.sleep(0.15)
            while self._status()[0] and time.monotonic() < end:
                time.sleep(0.05)

    def open(self):
        self.grip(110.0)

    # ---- 카메라 ----
    def camera(self):
        if self.cam is None:
            from rclpy.node import Node
            from sensor_msgs.msg import CameraInfo, Image

            def to_np(msg):
                import cv2
                if msg.encoding in ("bgr8", "rgb8"):
                    a = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)[:, :msg.width * 3]
                    a = a.reshape(msg.height, msg.width, 3)
                    return cv2.cvtColor(a, cv2.COLOR_RGB2BGR) if msg.encoding == "rgb8" else a.copy()
                return np.frombuffer(msg.data, np.uint16).reshape(msg.height, msg.step // 2)[:, :msg.width].copy()

            class Cam(Node):
                def __init__(self):
                    super().__init__("rl_policy_cam")
                    self.color = self.depth = self.intr = None
                    self.create_subscription(Image, "/camera/color/image_raw", lambda m: setattr(self, "color", to_np(m)), 10)
                    self.create_subscription(Image, "/camera/aligned_depth_to_color/image_raw",
                                             lambda m: setattr(self, "depth", to_np(m)), 10)
                    self.create_subscription(CameraInfo, "/camera/color/camera_info", lambda m: setattr(
                        self, "intr", {"fx": m.k[0], "fy": m.k[4], "ppx": m.k[2], "ppy": m.k[5]}), 10)
            self.cam = Cam()
        return self.cam

    def spin(self):
        self.rclpy.spin_once(self.camera(), timeout_sec=0.03)

    def close(self):
        try:
            self.rg.close_connection()
        except Exception:
            pass
        if self.cam is not None:
            self.cam.destroy_node()
        self.node.destroy_node()
        self.rclpy.shutdown()


# =========================================================== 실행
def ask(msg):
    return input(f"▶ {msg} (Enter=진행, q=중단): ").strip().lower() != "q"


def perceive(hw, args, specs):
    """관찰 자세에서 YOLO → 확정된 물품 1개의 Episode 재료. 실패면 None."""
    import cv2
    from ultralytics import YOLO
    model = YOLO(str(args.model))
    g2c = np.load(CALIB)
    cam = hw.camera()
    end = time.monotonic() + 10
    while cam.intr is None or cam.color is None or cam.depth is None:
        if time.monotonic() > end:
            raise RuntimeError("카메라 토픽을 받지 못함 → realsense 노드 확인")
        hw.spin()
    want = None if args.product is None else (YOLO_TO_PID.get(args.product) or args.product)
    print(f"인식 중: 화면 안에 다 보이고 {STABLE_N}프레임 그대로면 확정 (ESC: 중단)")
    last, count = None, 0
    while True:
        hw.spin()
        frame, depth = cam.color, cam.depth
        result = model(frame, conf=CONF_MIN, verbose=False)[0]
        dets = [d for d in yolo_detections(result, frame.shape) if want is None or d["pid"] == want]
        names = sorted(d["name"] for d in dets)
        ready = bool(dets) and all(d["full"] for d in dets)
        count = count + 1 if (ready and names == last) else (1 if ready else 0)
        last = names
        view = result.plot()
        cv2.putText(view, f"{names} {count}/{STABLE_N}" if ready else f"{names} (edge/none)", (10, 25),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, (0, 255, 0) if ready else (0, 0, 255), 2)
        cv2.imshow("rl_policy_real", view)
        if (cv2.waitKey(1) & 0xFF) == 27:
            cv2.destroyAllWindows()
            return None
        if count >= STABLE_N:
            break
    posx = hw.get_posx()
    cv2.destroyAllWindows(); cv2.waitKey(1)
    det = max(dets, key=lambda d: d["conf"])
    spec = specs[det["pid"]]
    m = measure(det, depth.copy(), cam.intr, posx, g2c, spec, args.z_corr)
    if m is None:
        print("⚠ 중심 깊이 없음 → 다시 시도")
        return None
    xy, top, yaw, (ml, ms), note = m
    table = top - spec["height"]
    print(f"\n인식: {det['name']} → {det['pid']} {NAMES[det['pid']]} (conf {det['conf']:.2f})")
    print(f"  중심 ({xy[0]:.1f}, {xy[1]:.1f}) mm, 윗면 z {top:.1f} mm (z 보정 {args.z_corr:+.0f}), "
          f"길이 방향 yaw {math.degrees(yaw):.1f}° ({note})")
    print(f"  화면 크기 {ml:.0f} × {ms:.0f} mm  vs  DB {spec['length']} × {spec['width']} × {spec['height']} mm")
    print(f"  → 작업대 z 추정 {table:.1f} mm (설정 {TABLE_Z_MM}) 차이 {table - TABLE_Z_MM:+.1f} mm")
    if abs(table - TABLE_Z_MM) > 15:
        print("  ⚠ 작업대 높이 차이가 15mm 넘음 → 윗면 높이가 틀렸을 수 있음 (z 보정 · 깊이 확인)")
    if det["pid"] not in TRAIN_PRODUCTS:
        print("  ⚠ 학습에 없던 물품")
    return det["pid"], spec, np.asarray(xy) / 1000.0, yaw, top / 1000.0


def run_episode(hw, pol, args, ep):
    """인식한 물품을 정책으로 집기: 규칙 이동(시작 지점) → 정책 스텝 반복 → 결과. 집기 시작 후엔 묻지 않음 (--step 제외)."""
    rng = np.random.default_rng()
    L = ep.p_size[0]
    s0 = (args.start_s if args.start_s is not None else float(rng.uniform(-START_SPAN, START_SPAN))) * L
    yaw0 = ep.p_yaw + math.pi / 2
    tcp_z0 = ep.p_top + START_TIP_ABOVE + (ep.tip_len(W_OPEN_MM) - TCP_Z)
    xy0 = ep.p_center + s0 * ep.p_axis
    _, _, now = hw.tcp()
    orient = down_orient_deg(yaw0, now[5])
    start = [xy0[0] * 1000, xy0[1] * 1000, tcp_z0 * 1000] + orient
    above = start[:2] + [start[2] + APPROACH_SAFE_ABOVE * 1000] + orient
    print(f"시작 지점: 길이 방향 {s0 * 1000:+.0f} mm ({s0 / L * 100:+.0f}%), 그리퍼 yaw {math.degrees(yaw0):.1f}° "
          f"→ TCP ({start[0]:.1f}, {start[1]:.1f}, {start[2]:.1f})")
    if not (WS_XY[0][0] <= start[0] <= WS_XY[0][1] and WS_XY[1][0] <= start[1] <= WS_XY[1][1]):
        print("⚠ 시작 지점이 학습 작업 공간 밖 → 중단")
        return
    if not ask("집기 시작"):
        return

    # ① 규칙 이동 (시뮬과 같음): 그리퍼 열기 → 시작 지점 10cm 위 → 수직 하강
    hw.open()
    print(f"그리퍼 열림 폭 {hw.width():.1f} mm")
    hw.movejx(above)
    hw.movel(start, vel=50.0, acc=100.0)

    # ② 강화학습 정책
    tcp, _, _ = hw.tcp()
    target_z = z_start = float(tcp[2])
    s_cmd = s0
    done, why = False, ""
    while not done:
        w = hw.width()
        tcp, yw, p = hw.tcp()
        tip = ep.tip_z(float(tcp[2]), w)
        grasped = ep.grasp_ok(hw.gripped(), float(tcp[2]), w)
        a = pol.act(ep.obs(tcp, yw, w, grasped))
        target_w = action_to_width(a[2])
        if ep.stage == 0 and not grasped:                          # 앞뒤 이동은 잡기 전만
            lim = SPAN * L
            s_cmd = float(np.clip(s_cmd + float(a[0]) * MOVE_STEP, -lim, lim))
        xy = ep.p_center + s_cmd * ep.p_axis
        z_low = ep.table_z + TIP_TABLE_CLEAR + (ep.tip_len(w) - TCP_Z)       # 손끝이 작업대 3mm 위 아래로 못 감
        z_high = (ep.tcp_z_grasp + Z_ABOVE_GRASPED) if (grasped and ep.tcp_z_grasp is not None) else z_start
        target_z = float(np.clip(target_z + float(a[1]) * MAX_DPOS, z_low, z_high))
        print(f"t{ep.t:3d} 단계{ep.stage} a=[{a[0]:+.2f} {a[1]:+.2f} {a[2]:+.2f}] 손끝−윗면 {(tip - ep.p_top) * 1000:+6.1f}mm "
              f"폭 {w:5.1f}→{target_w:5.1f}mm 잡힘 {'O' if grasped else 'X'} 남은높이 {ep.remain(float(tcp[2])) * 100:+5.1f}cm "
              f"유지 {ep.hold}/{HOLD_STEPS}")
        if args.step and not ask("이 스텝 실행"):
            why = "사용자 중단"
            break
        z_before = float(tcp[2])
        hw.movel([xy[0] * 1000, xy[1] * 1000, target_z * 1000] + p[3:6])
        if hw.last_w_cmd is None or abs(target_w - hw.last_w_cmd) >= 2.0:
            hw.grip(target_w)
        tcp_after, _, _ = hw.tcp()
        ep.vz = (float(tcp_after[2]) - z_before) * CONTROL_HZ          # 시뮬 크기 (스텝당 이동 × 15)
        ep.prev_action = a.astype(np.float32)
        w2 = hw.width()
        done, why = ep.update(float(tcp_after[2]), w2, ep.grasp_ok(hw.gripped(), float(tcp_after[2]), w2), target_w)
    print(f"\n=== {why} ({ep.t} 스텝) ===")

    # ③ 끝: 든 채로 멈춤 → 내려놓을지 물음
    _, _, p = hw.tcp()
    if ep.tcp_z_grasp is not None and hw.gripped():
        if input("▶ 내려놓을까요? (y = 잡은 높이로 내려가 열기 / Enter = 든 채로 끝): ").strip().lower() != "y":
            return
        hw.movel(p[:2] + [ep.tcp_z_grasp * 1000 + 2.0] + p[3:6], vel=30.0, acc=60.0)
    hw.open()
    _, _, p = hw.tcp()
    hw.movel(p[:2] + [max(p[2], z_start * 1000) + 60.0] + p[3:6], vel=50.0, acc=100.0)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--product", default=None, help="이 물품만 (YOLO 이름 예: chocoss, 또는 P005). 없으면 가장 확실한 것")
    ap.add_argument("--step", action="store_true", help="정책 스텝마다 Enter (첫 시험 권장)")
    ap.add_argument("--start-s", type=float, default=None, help="시작 지점 (길이 대비 −0.4~0.4). 없으면 무작위 (학습과 같음)")
    ap.add_argument("--force", type=float, default=10.0, help="RG2 쥐는 힘 N (3~40, 팀 기본 10)")
    ap.add_argument("--z-corr", type=float, default=Z_CORRECTION_MM, help="카메라로 잰 높이 보정 mm (팀 31)")
    ap.add_argument("--model", default=str(YOLO_DEFAULT), help="YOLO 모델 (.pt)")
    ap.add_argument("--policy", default=str(HERE / "policy_v6.npz"))
    args = ap.parse_args()

    pol = NumpyPolicy(args.policy)
    if pol.obs_dim != 26 or pol.meta.get("act_dim") != 3:
        raise SystemExit(f"v6 정책이 아님: {pol.meta}")
    specs = {p["product_id"]: p for p in json.loads(SEED_JSON.read_text(encoding="utf-8"))["products"]}
    hw = Hardware(args)
    try:
        _, _, now = hw.tcp()
        far = np.linalg.norm(np.array(now[:3]) - np.array(OBSERVE_POSX[:3])) > 5.0
        if far:                                                  # 이미 관찰 자세면 안 움직임
            if not ask(f"관찰 자세 {OBSERVE_POSX} 로 이동 (movejx)"):
                return
            hw.movejx(OBSERVE_POSX)
        got = perceive(hw, args, specs)
        if got is not None:
            pid, spec, xy, yaw, top = got
            run_episode(hw, pol, args, Episode(pid, spec, xy, yaw, top))
    except KeyboardInterrupt:
        print("\n중단 (Ctrl+C) — 로봇은 마지막 명령까지 움직였을 수 있음. 그리퍼 · 자세 확인")
    finally:
        hw.close()


if __name__ == "__main__":
    main()
