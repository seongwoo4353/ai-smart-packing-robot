"""여러 물품 잡기 강화학습 환경 v4 / v5 / v6 (Gymnasium). 기본 v4. v5 · v6 = GraspEnv(version=...) — 아래 v5 · v6 상수 참고.

과제: 6종 중 무작위 물품이 작업대 위 무작위 위치 · 방향에 놓임. 카메라(YOLO 흉내)가 준 대략적인 위치 · 방향 · 크기 ·
      종류를 보고 → 잡을 지점을 골라 그 위로 가고 → 그리퍼를 돌려 맞추고 → 내려가 잡고 → 5cm 들어 3초 유지하면 성공.
      (내려놓기 없음, 무게중심 = 물품 중앙: 사용자 결정)
물품: P002 오레오 · P003 아이셔츄 · P004 다이제 · P005 초코송이 · P006 초코비 · P007 초코픽 (P001 빼빼로 제외)
제어: 15 Hz, 손끝은 항상 아래.

시작 (매 판): 관찰 자세(카메라 촬영 위치)에서 출발 → 규칙 이동(movej 로 시작 지점 위 10cm → movel 수직 하강) → 강화학습 시작
놓는 곳 (매 판): 관찰 자세 카메라 화면 안 · 작업대 위 · 도달 715mm 이내 · 시작 IK 가능할 때까지 다시 뽑음
카메라 흉내 (매 판): 인식 중심 = 진짜 ± POS_NOISE, 인식 방향 = 진짜 ± YAW_NOISE, 인식 크기 = DB ± SIZE_NOISE
숨김 (시뮬만 앎): 진짜 위치 · 방향, 무게(DB ± 20%), 마찰(0.5 ~ 1.0)

Action (4, −1 ~ 1)
  0: 물품 길이 방향(인식) 앞뒤 이동 × 8mm / 스텝. 잡기 전에만 움직임 (잡은 뒤엔 무시 → 물건 끌고 다니지 않게)
     범위: 인식 중심 ± 0.5 × 길이. (사용자 결정: 무작위 지점에서 시작해 스스로 중앙을 찾아가도록)
  1: Δz × 8mm / 스텝
  2: 그리퍼 회전 × 4° / 스텝 (시작 방향 ± 180° 안)
  3: 그리퍼 목표 폭 0 ~ 104mm (목표를 물건보다 작게 줄수록 세게 쥠)

State (27, 대략 −1 ~ 1) — 실물에서도 얻을 수 있는 값만 (쥐는 힘 · 손목 힘 · 진짜 위치는 넣지 않음)
  0-5   물품 종류 (6칸)
  6-8   인식 크기 길이 · 폭 · 높이 / 0.25m
  9     DB 무게 / 0.3kg
  10    손끝 높이 − 인식 윗면 (/ 0.1m). 손끝 = TCP − (손끝길이(폭) − 206mm)
  11    TCP 위아래 속도 / 0.12 m/s
  12    지금 TCP 가 인식 길이 방향 몇 % 지점인가 (/ 0.5 × 길이)
  13    TCP 가 인식 폭 방향으로 벗어난 거리 / 0.05m
  14-15 그리퍼 − 물품 방향 차이 sin(2Δ), cos(2Δ)  (평행 그리퍼는 180° 대칭)
  16    회전 여유 (목표 yaw − 시작 yaw) / π
  17    그리퍼 실제 폭 / 110mm
  18    (폭 − 인식 폭) / 20mm
  19    잡았나 (양쪽 패드 0.5N 이상)
  20    들었나 (한 번 4cm 이상 들었으면 1)
  21    유지 진행도 (버틴 스텝 / 45)
  22-25 직전 행동
  26    잡기 시도 실패 횟수 / 3

단계: 0 잡기 전 · 1 잡음(들기 중) · 2 유지 → 45스텝(3초) 유지하면 성공
Reward
  과제 달성 (한 판에 1번): 잡기 +2, 들기(물건 바닥 4cm↑) +5, 1초 +3, 2초 +3, 3초 성공 +50
  중앙 잡기 최대 +5 (들기 순간 1번): 진짜 중앙과 길이 방향 거리 0 → +5, 길이의 20% 이상 → 0, 사이는 비례
     (가벼운 과자는 끝을 잡아도 물리적으로 거의 손해가 없어(실험: 오레오 40% 옆 6/6 성공) 점수로 알려줌)
  안정 +10: 성공 순간, 처음 쥔 순간부터 손 안 미끄러짐 < 2mm · 최대 기울기 < 3°
  진행 보상: Φ = K × (지난 단계 비중 합 + 지금 단계 비중 × 진행도). 잡기 전 = 손끝이 시작 높이에서 잡는 깊이 쪽으로,
            들기 = 들린 높이 / 4cm, 유지 = 버틴 스텝 / 45. 가까워진 만큼 +, 멀어지면 −
  잡고 있기 +0.05/스텝 (최대 60스텝, 물건이 5mm 이상 들렸을 때만)
  잡기 시도 실패(못 잡고 다시 엶 / 들기 전 놓침): k 번째 −2k, 3번 실패하면 포기 −10 종료
  닫았는데 제대로 못 잡은 채: −0.05/스텝 (꼬집고 버티기 방지)
파지 판정: 양쪽 패드가 옆면을 0.5N 이상 누름(접촉 방향 수평 60°↑) + 손끝이 실제 윗면 5mm 이상 아래, 3스텝 연속
  벌점: 들기 중 놓침(5스텝 연속, 5mm 이상 뜸) −5 종료 · 유지 중 놓침(3스텝 연속) −15 종료 · 넘어짐(15°↑)/밀림(20mm↑) −20 종료
        부서짐: 잡은 채 실제 손가락 폭 < (잡는 높이의 인식 폭 − 2mm) → −0.2/스텝 × 커리큘럼 비율
        (쥐는 세기는 힘이 아니라 폭으로만 평가: 실물 RG2 는 폭만 알려주고, 팀 실물 규칙도 "폭보다 약간 덜 닫기" — 사용자 결정.
         너무 약하면 미끄러져 안정 보너스를 못 받거나 놓침 벌점)
        너무 깊음(패드 아닌 로봇 부분이 물건에 닿음) −0.1/스텝, 손가락이 작업대에 닿음 −0.1/스텝,
        잡은 채 기울어짐(3°↑) −0.05/스텝, 시간 −0.01/스텝, 시간 초과(200스텝) −5
하드 제한: 지금 안 잡고 있으면 시작 높이보다 못 올라감 · 손끝은 작업대 3mm 위까지 · 잡은 뒤 최대 +8cm
"""
from __future__ import annotations

import json
import math
from pathlib import Path

import gymnasium as gym
import mujoco
import numpy as np

from sim.robot import HOME, Robot, down_R
from sim.scene import (GRASP_PRODUCTS, TABLE_Z, TCP_Z, build_grasp_scene, load_products, park_all, place_item)
from sim.tcp_controller import TcpController, tcp_yaw

ENV_VERSION = "v4"             # 기본 버전 (v4 동작은 그대로 유지 → 저장된 v4 모델 이어서 학습 가능)
# ---- v5 (version="v5" 일 때만, 사용자 결정 2026-12-02) ----------------------------------------
#  ① 유지 중 물품 움직임 벌점  ② 행동 변화량 벌점  ③ 유지는 목표 높이 ± 1cm 안에서만
#  + 목표 높이를 State 에 추가 (28칸), 매 판 3 ~ 12cm 무작위 (목표 조건부: 높이를 바꿔도 다시 학습 안 해도 되게)
V5_TARGET_RANGE = (0.030, 0.120)   # 목표 높이 (물건 바닥이 들린 높이, m)
V5_TARGET_TOL = 0.010              # 유지로 세는 범위: 목표 ± 1cm
V5_Z_ABOVE_GRASPED = 0.150         # 잡은 뒤 천장 (목표 12cm + 여유)
V5_STILL_K = -0.2                  # ① 유지 중 움직임 벌점 최대 (스텝당)
V5_STILL_V, V5_STILL_W = 0.02, math.radians(11.0)       # v / 2cm/s + ω / 11°/s 가 1 이면 최대 벌점
V5_STILL_DEAD_V, V5_STILL_DEAD_W = 0.002, math.radians(1.0)   # 이보다 작으면 0 (시뮬 미세 떨림)
V5_SMOOTH_K = -0.02                # ② 행동 변화량 제곱 평균 × 이 값 (스텝당, 모든 단계)
# ---- v6 (version="v6", 사용자 결정 2026-12-02: 처음부터 학습) ------------------------------------
#  v5 전부 + 그리퍼 회전 없음 (행동 3칸: 앞뒤 · 위아래 · 그리퍼 폭)
#  시작 그리퍼 방향 = 진짜 폭 방향 ± "열린 그리퍼에 들어가는" 각도 안에서 무작위 (물품마다 계산, V6_YAW_MAX)
#  State 26칸: v5 에서 회전 명령량 · 직전 회전 행동 칸 뺌 (그리퍼-물품 각도 sin · cos 는 남김)
#  중앙 잡기 보너스 없음 (사용자 결정: 정답 힌트 제거). 인식 중심까지 거리 State 는 남김 (YOLO 가 주는 정보)
V6_OPEN_MARGIN = 0.008            # 비스듬히 본 물품 폭 ≤ 최대 열림 − 8mm 인 각도까지만
# v6 추가 (사용자 결정 2026-12-02, 140만 스텝 진단 후: 목표 높이를 거꾸로 씀 · 끝까지 오므림)
V6_TARGET = 0.050                 # 목표 높이 5cm 고정
V6_GRIP_MIN_MM = 10.0             # 그리퍼 행동 범위 = 잡는 높이 인식 폭 − 10mm ~ 최대 열림 (제약조건)
V6_GRIP_LIMIT = False             # 위 제한 끔 (2026-12-03 사용자 결정: 켜면 초반 행동이 '열고 떠 있기' → 80만 스텝 동안 안 잡음)
#  State 마지막 칸 = 목표까지 남은 높이 (잡은 뒤 TCP 가 올라간 높이 − 목표, 잡기 전 = −목표) / 0.05
CALIB = Path(__file__).resolve().parents[1] / "assets/rg2_calib.json"
PADS = ("rg2_left_inner_finger", "rg2_right_inner_finger")

# ---- 무작위화 ----------------------------------------------------------------
# 물품 놓는 곳: 아래 4 조건을 모두 만족할 때까지 다시 뽑음 (사용자 결정)
#   1) 물품 모든 꼭짓점(윗면 · 바닥)이 관찰 자세 카메라 화면 안 (가장자리 CAM_MARGIN_PX)
#   2) 작업대 위 (가장자리 BENCH_MARGIN)  3) 로봇 바닥 ~ 물품 중심 수평 거리 ≤ REACH_MAX  4) 시작 자세 IK 성공
SAMPLE_X, SAMPLE_Y = (0.25, 0.75), (-0.40, 0.00)   # 뽑는 상자 (이 안에서 조건 검사)
BENCH_X, BENCH_Y = (-0.26, 0.94), (-0.325, 0.325)  # 작업대 윗면 (scene.py workbench)
BENCH_MARGIN = 0.020
REACH_MAX = 0.715          # 팀 계획 파트 도달 한도 (develop 커밋 a0d1b6f "도달 한도 715")
# 카메라 (팀 robot_control/config/robot.yaml 값 복사, 2026-12-01). 계산 방식은 팀 vision_refine.depth_to_base_points 와 같음
CAM_OBSERVE_POSX = (568.2, -108.3, 287.6, 180.0, 180.0, 0.0)      # camera_scan.observe_posx (mm, ZYZ deg)
CAM_T_TCP2CAM = np.array([                                           # vision.T_gripper2camera (TCP → 카메라, mm)
    [-0.999516680879596, 0.030969469183343944, 0.0027012260063088225, 31.770709538429266],
    [-0.03093525186238189, -0.9994505176174905, 0.011902647870827981, 76.68981324848014],
    [0.0030683604166567013, 0.011813331986668452, 0.9999255124016622, -176.92147693125412],
    [0.0, 0.0, 0.0, 1.0]])
CAM_W, CAM_H, CAM_FX, CAM_FY = 1280, 720, 909.0, 909.0              # robot.yaml 주석 "fx 909, 1280×720"
CAM_PPX, CAM_PPY = 640.0, 360.0                                      # [추정] 화면 중앙 (camera_info 확인 필요)
CAM_MARGIN_PX = 10                                                   # camera_scan.edge_margin_px
CAM_Z_CORRECTION = 31.0                                              # vision.z_correction_mm (실물 임시 보정) [추정 반영]
POS_NOISE = 0.005                                  # 인식 중심 오차 ± (m)
YAW_NOISE = math.radians(5.0)                      # 인식 방향 오차 ±
SIZE_NOISE = 0.002                                 # 인식 크기 오차 ± (m)
MASS_SCALE = (0.9, 1.3)                            # DB 무게 × 이 범위 [추정] DB 는 과자 내용물 무게 → 포장 무게 포함해 무거운 쪽 확장
FRICTION_RANGE = (0.5, 1.0)
START_SPAN = 0.4                                   # 시작 지점: 인식 중심 ± 0.4 × 길이
START_YAW_OFF = math.radians(90.0)                 # 시작 그리퍼 방향 어긋남 ±
START_TIP_ABOVE = 0.030                            # 시작: 손끝이 인식 윗면 3cm 위
# 관찰 자세 → 시작 지점 규칙 이동 (사용자 결정: 카메라 촬영 위치에서 출발)
APPROACH_SAFE_ABOVE = 0.10  # ① 관절 보간으로 "시작 지점 위 + 10cm" 까지 (movej), ② 수직으로 내려옴 (movel)
APPROACH_JOINT_SPEED = 0.8  # rad/s (관절 보간 최대 관절 속도)
APPROACH_DOWN_SPEED = 0.15  # m/s (수직 하강)
APPROACH_PUSH_MAX = 0.002   # 이동 중 물품이 이보다 밀리거나
APPROACH_TILT_MAX = 1.0     # 이보다 기울면(°) 그 배치를 버리고 다시 뽑음 (정책 잘못이 아닌 벌점 방지)

# ---- 과제 · 판정 ---------------------------------------------------------------
LIFT_OK = 0.040            # 물건 바닥이 이만큼 들리면 들기 달성
HOLD_MID1, HOLD_MID2, HOLD_STEPS = 15, 30, 45      # 1 · 2 · 3 초
MAX_STEPS = 200
SPAN = 0.5                 # 앞뒤 이동 범위: 인식 중심 ± 0.5 × 길이
MOVE_STEP = 0.008          # 앞뒤 이동 한 스텝 최대 (m)
CENTER_BONUS_RANGE = 0.2   # 중앙 잡기 보너스: 진짜 중앙과 거리 0 → 만점, 길이의 20% 이상 → 0 (사이는 비례)
TIP_TABLE_CLEAR = 0.003    # 손끝 최소 높이 (작업대 위)
Z_ABOVE_GRASPED = 0.080    # 잡은 상태에서 잡은 높이 위로 허용
DEPTH_MAX = 0.030          # 진행 보상의 "잡는 깊이" 기준 (윗면 아래 30mm, 낮은 물건은 높이 − 4mm)
CONTACT_N = 0.5
# 제대로 잡기 판정 (v4 50만 스텝 학습에서 "시작하자마자 닫아 손끝으로 윗모서리를 꼬집고 버티기" 꼼수 발견 → 강화)
SIDE_NZ_MAX = 0.5          # 패드 접촉 방향(법선)의 수직 성분이 이보다 작아야 "옆면을 누름" (기울기 60° 이상)
GRASP_MIN_DEPTH = 0.005    # 손끝이 실제 윗면보다 이만큼 이상 내려가 있어야 잡기로 인정
HOLD_BONUS_LIFT = 0.005    # "잡고 있기" 보너스는 물건이 이만큼 이상 들렸을 때만
BAD_CLOSE = -0.05          # 잡기 시도 중(물품 폭 이하로 닫음)인데 제대로 못 잡은 채면 스텝마다
CRUSH_MM = 2.0
STABLE_SLIP_MM, STABLE_TILT_DEG = 2.0, 3.0
TILT_WARN_DEG, TILT_FAIL_DEG, PUSH_FAIL_M = 3.0, 15.0, 0.020
GRASP_BONUS_MAX = 60
K_SHAPE = 2.0
STAGE_W = (1.0, 2.5, 1.0)  # 잡기 전 · 들기 · 유지

R = dict(grasp=2.0, lift=5.0, hold1=3.0, hold2=3.0, success=50.0, stable=10.0, holding=0.05, center=5.0,
         drop=-5.0, drop_late=-15.0, knock=-20.0, crush=-0.2, deep=-0.1, table=-0.1, tilt=-0.05,
         time=-0.01, timeout=-5.0, give_up=-10.0)
# 잡기 시도 실패 (사용자 결정): 물품 폭 이하로 닫았다가 못 잡고 다시 엶, 또는 잡았다가 들기 전에 놓침 → 실패 1회
FAIL_STEP = -2.0           # k 번째 실패 벌점 = FAIL_STEP × k  (−2, −4, −6 …: 계속 실패할수록 커짐)
MAX_FAILS = 3              # 이만큼 실패하면 포기로 보고 종료 (+ give_up)
ATTEMPT_CLOSE_MM = 1.0     # 목표 폭 ≤ 물품 폭 − 이 값 → 잡기 시도 시작
ATTEMPT_OPEN_MM = 10.0     # 목표 폭 ≥ 물품 폭 + 이 값 → 다시 엶 (시도 끝)

# 학습 · 평가에서 매 판 뽑는 물품. P003(아이셔츄 · 마이쮸, 높이 12mm) 제외 — 사용자 결정 (2026-12-02, "절대 안 됨").
# State 의 물품 종류 칸은 장면의 6종(GRASP_PRODUCTS) 그대로 → State 크기 같음 → 기존 모델 이어서 학습 가능
TRAIN_PRODUCTS = tuple(p for p in GRASP_PRODUCTS if p != "P003")

NAMES = {"P002": "오레오", "P003": "아이셔츄", "P004": "다이제", "P005": "초코송이", "P006": "초코비", "P007": "초코픽"}
HEX_FLATS = 0.0779          # 초코비 면 사이 (메시 실측)
FRUSTUM_TOP, FRUSTUM_BOTTOM = 0.065, 0.039         # 초코픽 위 · 아래 지름


def _zyz(a, b, c):
    """두산 ZYZ (deg) → 회전행렬 = Rz(a) Ry(b) Rz(c)."""
    a, b, c = (math.radians(v) for v in (a, b, c))
    rz = lambda t: np.array([[math.cos(t), -math.sin(t), 0], [math.sin(t), math.cos(t), 0], [0, 0, 1]])
    ry = lambda t: np.array([[math.cos(t), 0, math.sin(t)], [0, 1, 0], [-math.sin(t), 0, math.cos(t)]])
    return rz(a) @ ry(b) @ rz(c)


def _camera_pose():
    """관찰 자세에서 카메라의 BASE 자세 4×4 (mm)."""
    x, y, z, a, b, c = CAM_OBSERVE_POSX
    tcp = np.eye(4)
    tcp[:3, :3], tcp[:3, 3] = _zyz(a, b, c), (x, y, z)
    bc = tcp @ CAM_T_TCP2CAM
    bc[2, 3] += CAM_Z_CORRECTION
    return bc


CAM_POSE = _camera_pose()
CAM_INV = np.linalg.inv(CAM_POSE)


def camera_sees(points_m) -> bool:
    """BASE 점들(m) 이 모두 관찰 자세 카메라 화면 안(가장자리 여유 포함)인가."""
    p = np.c_[np.asarray(points_m) * 1000.0, np.ones(len(points_m))] @ CAM_INV.T
    if np.any(p[:, 2] <= 0):
        return False
    u = CAM_FX * p[:, 0] / p[:, 2] + CAM_PPX
    v = CAM_FY * p[:, 1] / p[:, 2] + CAM_PPY
    m = CAM_MARGIN_PX
    return bool(np.all((u >= m) & (u <= CAM_W - m) & (v >= m) & (v <= CAM_H - m)))


def item_corners(x, y, yaw, size_xy, h):
    """물품 둘레 상자의 꼭짓점 8개 (바닥 · 윗면, BASE m). size_xy = (물품 x 방향, y 방향) 전체 길이."""
    c, s = math.cos(yaw), math.sin(yaw)
    pts = []
    for dx in (-0.5, 0.5):
        for dy in (-0.5, 0.5):
            lx, ly = dx * size_xy[0], dy * size_xy[1]
            for z in (TABLE_Z, TABLE_Z + h):
                pts.append((x + c * lx - s * ly, y + s * lx + c * ly, z))
    return np.array(pts)


def placement_ok(x, y, yaw, size_xy, h) -> bool:
    """조건 1 ~ 3 (카메라 화면 안 · 작업대 위 · 도달 거리). 4) IK 는 reset 에서."""
    if math.hypot(x, y) > REACH_MAX:
        return False
    pts = item_corners(x, y, yaw, size_xy, h)
    if (pts[:, 0].min() < BENCH_X[0] + BENCH_MARGIN or pts[:, 0].max() > BENCH_X[1] - BENCH_MARGIN or
            pts[:, 1].min() < BENCH_Y[0] + BENCH_MARGIN or pts[:, 1].max() > BENCH_Y[1] - BENCH_MARGIN):
        return False
    return camera_sees(pts)


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class GraspEnv(gym.Env):
    metadata = {"render_modes": []}

    def __init__(self, seed: int | None = None, products=TRAIN_PRODUCTS, randomize: bool = True,
                 version: str = ENV_VERSION):
        if version not in ("v4", "v5", "v6"):
            raise ValueError(f"version 은 v4 · v5 · v6: {version}")
        self.version = version
        self.v6 = version == "v6"
        self.v5 = version in ("v5", "v6")      # v6 은 v5 기능을 모두 포함
        self.lift_target = None        # v5 목표 높이 (m)
        xml, self.specs = build_grasp_scene()
        self.m = mujoco.MjModel.from_xml_string(xml)
        self.d = mujoco.MjData(self.m)
        self.rb = Robot(self.m, self.d)
        self.products = tuple(products)
        self.all_products = tuple(self.specs)
        self.randomize = randomize
        self.penalty_scale = 1.0
        self.bench = self.m.geom("workbench").id
        self.base_mass = {p: float(self.m.body_mass[self.m.body(f"item_{p}").id]) for p in self.all_products}
        self.base_inertia = {p: self.m.body_inertia[self.m.body(f"item_{p}").id].copy() for p in self.all_products}
        cal = json.loads(CALIB.read_text())
        self._gap = np.array(cal["gap_mm"])[::-1]
        self._ang = np.array(cal["angle_rad"])[::-1]
        self._tip = np.array(cal["tip_len_mm"])[::-1]
        self.w_open = float(self._gap[-1])
        self.ctl = TcpController(self.rb)
        self.ctl.ws_low[:2] = (0.15, -0.45)
        self.ctl.ws_high[:2] = (0.80, 0.30)
        # 관찰 자세 관절값 (팀 robot.yaml observe_posx, IK 로 한 번 계산. J6 ≈ 169° 로 팀 기록 "J6 +180°" 와 맞음)
        x, y, z, a, b, c = CAM_OBSERVE_POSX
        self.rb.reset_pose(HOME)
        q, ok, *_ = self.rb.ik(np.array([x, y, z]) / 1000, _zyz(a, b, c), q0=HOME)
        if not ok:
            raise RuntimeError("관찰 자세 IK 실패")
        self.q_observe = q
        self.viewer_hook = None      # watch 용: 규칙 이동 중 화면 갱신 함수 hook(sim_seconds)
        self.action_space = gym.spaces.Box(-1.0, 1.0, shape=(3 if self.v6 else 4,), dtype=np.float32)
        n_obs = 26 if self.v6 else (28 if self.v5 else 27)
        self.observation_space = gym.spaces.Box(-5.0, 5.0, shape=(n_obs,), dtype=np.float32)
        self._seed = seed

    # ---- 보조 ---------------------------------------------------------------
    def footprint_xy(self):
        """물품을 위에서 본 둘레 상자 (물품 x, y 방향 전체 길이, m). 원기둥 · 원뿔대는 지름 정사각형, 육각은 메시 실측."""
        if self.pid == "P006":
            return (0.090, HEX_FLATS)
        if self.pid == "P007":
            return (FRUSTUM_TOP, FRUSTUM_TOP)
        return (float(self.true_size[0]), float(self.true_size[1]))

    def yaw_max(self, pid=None):
        """v6: 그리퍼 닫히는 축이 물품 폭 방향에서 몇 도까지 어긋나도 열린 그리퍼에 들어가는지 (rad).
        상자: 비스듬히 본 폭 = 길이·sinθ + 폭·cosθ ≤ 최대 열림 − V6_OPEN_MARGIN 인 최대 θ.
        원기둥(다이제) · 원뿔대(초코픽) · 육각(초코비, 모서리 90mm) 은 어느 방향이든 들어감 → 90°."""
        pid = pid or self.pid
        if pid in ("P004", "P006", "P007"):
            return math.pi / 2
        l, w = self.specs[pid]["length"] / 1000.0, self.specs[pid]["width"] / 1000.0
        lim = self.w_open / 1000 - V6_OPEN_MARGIN
        th = np.linspace(0.0, math.pi / 2, 9001)
        ok = l * np.sin(th) + w * np.cos(th) <= lim         # θ 가 커질수록 넓어짐 (θ < 90° 구간에서 l > w)
        if not ok[0]:
            raise ValueError(f"{pid}: 폭 {w*1000:.0f}mm 가 열린 그리퍼에 안 들어감")
        return float(math.pi / 2 if ok.all() else th[np.argmin(ok) - 1])

    def set_penalty_scale(self, x: float):
        """자동 커리큘럼 (train_lift 가 호출). 부서짐 벌점 비율 0 ~ 1."""
        self.penalty_scale = float(np.clip(x, 0.0, 1.0))

    def width_to_angle(self, w_mm):
        return float(np.interp(w_mm, self._gap, self._ang))

    def tip_len(self, w_mm):
        return float(np.interp(w_mm, self._gap, self._tip)) / 1000

    def tip_z(self, tcp_z, w_mm):
        return tcp_z - (self.tip_len(w_mm) - TCP_Z)

    def contact_width(self, depth_m, perceived=True):
        """손끝이 윗면에서 depth 만큼 내려갔을 때 손가락이 닿는 물건 폭 (m). 초코픽은 아래로 갈수록 좁아짐."""
        pid = self.pid
        if pid == "P007":
            h = self.p_size[2] if perceived else self.true_size[2]
            return FRUSTUM_TOP - (FRUSTUM_TOP - FRUSTUM_BOTTOM) * float(np.clip(depth_m / h, 0, 1))
        if pid == "P006":
            return HEX_FLATS
        return float(self.p_size[1] if perceived else self.true_size[1])

    def _contacts(self):
        """물품과의 접촉: (왼 패드 옆면 힘, 오른 패드 옆면 힘, 패드 아닌 로봇 부분 닿음, 손가락-작업대 닿음).
        패드 힘은 접촉 방향이 수평에 가까운 것(옆면을 누름)만 셈 — 윗모서리 꼬집기는 빠짐."""
        f6, left, right, deep, table = np.zeros(6), 0.0, 0.0, False, False
        for i, c in enumerate(self.d.contact[:self.d.ncon]):
            g1, g2 = c.geom1, c.geom2
            if self.item_geom in (g1, g2):
                other = g2 if g1 == self.item_geom else g1
                name = self.m.body(self.m.geom_bodyid[other]).name
                if name in PADS:
                    if abs(c.frame[2]) >= SIDE_NZ_MAX:            # 위아래로 누르는 접촉 (모서리 · 윗면) 제외
                        continue
                    mujoco.mj_contactForce(self.m, self.d, i, f6)
                    if "left" in name:
                        left += abs(f6[0])
                    else:
                        right += abs(f6[0])
                elif name.startswith(("rg2_", "link_")):
                    deep = True
            elif self.bench in (g1, g2):
                other = g2 if g1 == self.bench else g1
                if self.m.body(self.m.geom_bodyid[other]).name.startswith("rg2_"):
                    table = True
        return left, right, deep, table

    def _measure(self):
        tcp, R = self.rb.tcp_pose()
        fl, fr, deep, table = self._contacts()
        p = self.d.xpos[self.item]
        Rm = self.d.xmat[self.item].reshape(3, 3)
        width = self.rb.grip_width_mm()
        rel_xy = tcp[:2] - self.p_center
        tip = self.tip_z(float(tcp[2]), width)
        depth_true = float(p[2] + self.true_size[2] / 2 - tip)          # 실제 윗면 − 손끝 (보상 판정용)
        return dict(
            tcp=tcp.copy(), tcp_yaw=tcp_yaw(R), width=width, tip=tip, depth_true=depth_true,
            s=float(rel_xy @ self.p_axis), lat=float(rel_xy @ self.p_perp),
            grasped=bool(fl > CONTACT_N and fr > CONTACT_N and depth_true >= GRASP_MIN_DEPTH),
            touching=bool(fl > 0 or fr > 0), force=float(max(fl, fr)),
            deep=deep, table=table,
            lift=float(p[2] - self.z_item0),
            push=float(np.linalg.norm(p[:2] - self.true_xy)),
            tilt=math.degrees(math.acos(np.clip(Rm[2, 2], -1, 1))),
            rel=(p - tcp).copy(),
        )

    # ---- 관찰 자세 → 시작 지점 (규칙 이동) ---------------------------------------
    def _run(self, seconds):
        """시뮬 진행 (watch 가 연결돼 있으면 20ms 마다 화면 갱신)."""
        n = max(1, int(round(seconds / 0.02)))
        for _ in range(n):
            self.rb.step(seconds / n)
            if self.viewer_hook is not None:
                self.viewer_hook(seconds / n)

    def _approach(self, goal_pos, goal_yaw):
        """관찰 자세에서 goal (손끝 열림 시작 자세) 까지: ① 관절 보간으로 goal 위 안전 높이 ② 수직 하강. 성공 여부."""
        grip = self.rb.rg2_range[0]
        above = goal_pos + np.array([0.0, 0.0, APPROACH_SAFE_ABOVE])
        q1, ok1, *_ = self.rb.ik(above, down_R(goal_yaw), q0=self.q_observe)
        if not ok1:
            return False
        q0 = self.rb.q()
        steps = max(2, int(max(float(np.abs(q1 - q0).max()) / APPROACH_JOINT_SPEED, 0.5) / 0.02))
        for k in range(1, steps + 1):                               # ① movej
            self.rb.set_targets(q0 + (q1 - q0) * k / steps, grip)
            self._run(0.02)
        q = q1
        n = max(2, int(APPROACH_SAFE_ABOVE / APPROACH_DOWN_SPEED / 0.02))
        for k in range(1, n + 1):                                   # ② movel (수직)
            q, ok, *_ = self.rb.ik(above + (goal_pos - above) * k / n, down_R(goal_yaw), q0=q)
            if not ok:
                return False
            self.rb.set_targets(q, grip)
            self._run(0.02)
        self._run(0.3)                                              # 따라오고 물건 정착
        tcp, _ = self.rb.tcp_pose()
        return bool(np.linalg.norm(tcp - goal_pos) < 0.003)

    # ---- 진행도 Φ -----------------------------------------------------------
    def _progress(self, s):
        if self.stage == 0:
            p = (self.tip_start - s["tip"]) / max(self.tip_start - self.tip_goal, 1e-6)
        elif self.stage == 1:
            p = s["lift"] / (self.lift_target if self.v5 else LIFT_OK)
        else:
            p = self.hold / HOLD_STEPS
        return K_SHAPE * (sum(STAGE_W[:self.stage]) + STAGE_W[self.stage] * float(np.clip(p, 0.0, 1.0)))

    def _remain(self):
        """v6: 목표까지 남은 높이 (m, 음수 = 더 올려야 함). 실물도 아는 값: 잡은 순간 TCP 높이 기준 지금 TCP 높이."""
        if self.rel_grasp is None:
            return -self.lift_target
        up = float(self.rb.tcp_pose()[0][2]) - self.tcp_z_grasp
        return float(np.clip(up - self.lift_target, -3 * 0.05, 3 * 0.05))

    def action_to_width(self, a_grip):
        """그리퍼 행동 [-1, 1] → 목표 폭 mm. 0 ~ 최대 열림 (v6 + V6_GRIP_LIMIT 이면 인식 폭 − 10mm ~ 최대 열림)."""
        lo = self.w_cmd_min if (self.v6 and V6_GRIP_LIMIT) else 0.0
        return lo + (float(a_grip) + 1.0) / 2.0 * (self.w_open - lo)

    def width_to_action(self, w_mm):
        lo = self.w_cmd_min if (self.v6 and V6_GRIP_LIMIT) else 0.0
        return float(np.clip(2.0 * (w_mm - lo) / (self.w_open - lo) - 1.0, -1.0, 1.0))

    def _obs(self, s):
        onehot = [1.0 if p == self.pid else 0.0 for p in self.all_products]
        dyaw = s["tcp_yaw"] - (self.p_yaw + math.pi / 2)
        return np.array([
            *onehot,
            *(self.p_size / 0.25),
            self.db_mass / 0.3,
            (s["tip"] - self.p_top) / 0.1,
            self.vz / 0.12,
            s["s"] / (0.5 * self.p_size[0]),
            s["lat"] / 0.05,
            math.sin(2 * dyaw), math.cos(2 * dyaw),
            *([] if self.v6 else [(self.ctl.target_yaw - self.ctl.yaw0) / math.pi]),   # v6: 회전 없음 → 뺌
            s["width"] / 110.0,
            np.clip((s["width"] / 1000 - self.p_size[1]) / 0.020, -2, 2),
            float(s["grasped"]),
            float(self.stage >= 2),
            self.hold / HOLD_STEPS,
            *(self.prev_action[[0, 1, 3]] if self.v6 else self.prev_action),      # v6: 회전 칸 뺌
            self.fails / MAX_FAILS,
            *([self._remain() / 0.05] if self.v6 else [self.lift_target / 0.15] if self.v5 else []),   # v6: 남은 높이, v5: 목표 높이
        ], dtype=np.float32)

    # ---- Gym API ------------------------------------------------------------
    def reset(self, *, seed=None, options=None):
        super().reset(seed=seed if seed is not None else self._seed)
        self._seed = None
        rng = self.np_random
        self.pid = (options or {}).get("product") or self.products[int(rng.integers(len(self.products)))]
        spec = self.specs[self.pid]
        self.item = self.m.body(f"item_{self.pid}").id
        self.item_geom = self.m.geom(f"item_{self.pid}_geom").id
        self.item_dof = self.m.body(self.item).dofadr[0]          # 물품 자유 관절 속도 위치 (v5 움직임 벌점용)
        self.true_size = np.array([spec["length"], spec["width"], spec["height"]]) / 1000.0
        self.db_mass = self.base_mass[self.pid]
        # 숨김 물성 (모양이 아닌 값이라 실행 중 변경 안전)
        if self.randomize:
            k = float(rng.uniform(*MASS_SCALE))
            fr = float(rng.uniform(*FRICTION_RANGE))
        else:
            k, fr = 1.0, 0.8
        self.mass, self.friction = self.db_mass * k, fr
        self.m.body_mass[self.item] = self.mass
        self.m.body_inertia[self.item] = self.base_inertia[self.pid] * k
        self.m.geom_friction[self.item_geom][0] = fr

        size_xy = self.footprint_xy()
        nz = (lambda a: float(rng.uniform(-a, a))) if self.randomize else (lambda a: 0.0)
        for attempt in range(500):
            x, y = rng.uniform(*SAMPLE_X), rng.uniform(*SAMPLE_Y)
            yaw = rng.uniform(-math.pi, math.pi)
            if not placement_ok(x, y, yaw, size_xy, self.true_size[2]):      # 조건 1 ~ 3
                continue
            mujoco.mj_resetData(self.m, self.d)
            self.rb.reset_pose(self.q_observe, grip=self.rb.rg2_range[0])     # 관찰 자세에서 출발
            park_all(self.m, self.d)
            place_item(self.m, self.d, self.pid, x, y, yaw)
            mujoco.mj_forward(self.m, self.d)
            self.true_xy = np.array([x, y])
            self.true_yaw = yaw
            # 카메라 흉내 (인식값)
            self.p_center = self.true_xy + np.array([nz(POS_NOISE), nz(POS_NOISE)])
            self.p_yaw = wrap(yaw + nz(YAW_NOISE))
            self.p_size = self.true_size + np.array([nz(SIZE_NOISE) for _ in range(3)])
            self.p_axis = np.array([math.cos(self.p_yaw), math.sin(self.p_yaw)])
            self.p_perp = np.array([-math.sin(self.p_yaw), math.cos(self.p_yaw)])
            self.p_top = TABLE_Z + self.p_size[2]
            # 시작 자세: 인식 길이 방향 아무 지점, 손끝(열림) 이 인식 윗면 3cm 위, 그리퍼 방향 어긋남
            s0 = float(rng.uniform(-START_SPAN, START_SPAN)) * self.p_size[0]
            tcp_z0 = self.p_top + START_TIP_ABOVE + (self.tip_len(self.w_open) - TCP_Z)
            if self.v6:                                      # 잡을 수 있는 각도 안에서만 어긋남 (진짜 방향 기준)
                ym = self.yaw_max()
                yaw0 = self.true_yaw + math.pi / 2 + float(rng.uniform(-ym, ym))
            else:
                yaw0 = self.p_yaw + math.pi / 2 + float(rng.uniform(-START_YAW_OFF, START_YAW_OFF))
            _, R_now = self.rb.tcp_pose()                    # 180° 대칭 → 지금 방향에서 가까운 쪽
            yaw0 += round((tcp_yaw(R_now) - yaw0) / math.pi) * math.pi
            self._run(0.2)                                   # 관찰 자세에서 물건 정착 (사진 찍는 시점)
            item_p0 = self.d.xpos[self.item].copy()
            if not self._approach(np.r_[self.p_center + s0 * self.p_axis, tcp_z0], yaw0):   # 조건 4 (+ 이동 성공)
                continue
            moved = float(np.linalg.norm(self.d.xpos[self.item][:2] - item_p0[:2]))
            tilt0 = math.degrees(math.acos(np.clip(self.d.xmat[self.item].reshape(3, 3)[2, 2], -1, 1)))
            if moved <= APPROACH_PUSH_MAX and tilt0 <= APPROACH_TILT_MAX:
                break
        else:
            raise RuntimeError(f"{self.pid}: 조건을 만족하는 배치를 500번 안에 못 찾음")
        self.place_attempts = attempt + 1
        self.true_xy = self.d.xpos[self.item][:2].copy()     # 정착 후 실제 위치 (밀림 판정 기준)
        self.z_item0 = float(self.d.xpos[self.item][2])
        self.ctl.ws_low[2] = TABLE_Z                         # 매 스텝 폭에 맞춰 다시 정함
        self.ctl.ws_high[2] = tcp_z0
        self.ctl.reset()
        self.tcp_z_start = tcp_z0
        self.s_cmd = s0
        depth = min(DEPTH_MAX, self.p_size[2] - 0.004)
        self.tip_start = self.p_top + START_TIP_ABOVE
        self.tip_goal = self.p_top - depth
        # v6 그리퍼 행동 하한: 계획한 잡는 높이의 인식 폭 − 10mm (그보다 세게는 못 쥠)
        self.w_cmd_min = max(0.0, 1000 * self.contact_width(depth) - V6_GRIP_MIN_MM)

        self.stage, self.hold, self.t, self.lost, self.grasp_steps, self.grasp_bonus = 0, 0, 0, 0, 0, 0
        self.last_grasped, self.done_flags = False, set()
        self.rel_grasp, self.max_slip, self.max_tilt, self.w_ref = None, 0.0, 0.0, None
        self.center_off = None         # 들기 순간 진짜 중앙과 길이 방향 거리 (m, 분석용)
        self.fails, self.in_attempt, self.need_open = 0, False, False   # 잡기 시도 실패 세기
        if self.v5:
            self.lift_target = V6_TARGET if self.v6 else float(rng.uniform(*V5_TARGET_RANGE))
        self.vz = 0.0
        self.prev_action = np.zeros(4, dtype=np.float32)
        self.episode_rewards = {}
        s = self._measure()
        self.phi = self._progress(s)
        return self._obs(s), {"product": self.pid}

    def _give(self, key, value, rew):
        self.episode_rewards[key] = self.episode_rewards.get(key, 0.0) + value
        return rew + value

    def _once(self, key, rew):
        if key in self.done_flags:
            return rew
        self.done_flags.add(key)
        return self._give(key, R[key], rew)

    def step(self, action):
        a = np.clip(np.asarray(action, dtype=np.float32), -1.0, 1.0)
        if self.v6:                                          # v6 행동 3칸 → 내부 4칸 (회전 = 0)
            a = np.array([a[0], a[1], 0.0, a[2]], dtype=np.float32)
        target_w = self.action_to_width(a[3])
        s_prev = self._measure()
        # ① 물품 길이 방향 앞뒤 이동 (잡기 전에만). 목표 xy = 인식 중심 + s × 인식 길이 축
        if self.stage == 0 and not self.last_grasped:
            lim = SPAN * self.p_size[0]
            self.s_cmd = float(np.clip(self.s_cmd + float(a[0]) * MOVE_STEP, -lim, lim))
            self.ctl.target_pos[:2] = self.p_center + self.s_cmd * self.p_axis
        # ② 하드 제한: 높이
        # 손끝 바닥 제한은 "지금 실제 손가락 폭" 기준. (목표 폭 기준이면 물건에 막혀 덜 닫혔을 때 손끝이 실제보다
        #  낮다고 계산 → 바닥이 과하게 올라가 TCP 를 밀어 올림. v4 점검에서 초코송이(35mm) 를 못 잡던 원인)
        # 닫히는 도중 손끝이 작업대에 닿으면 "작업대 닿음" 벌점 + 실제 충돌로 막힘
        w_now = s_prev["width"]
        self.ctl.ws_low[2] = TABLE_Z + TIP_TABLE_CLEAR + (self.tip_len(w_now) - TCP_Z)
        z_above = V5_Z_ABOVE_GRASPED if self.v5 else Z_ABOVE_GRASPED
        self.ctl.ws_high[2] = (self.tcp_z_grasp + z_above) if (self.last_grasped and self.rel_grasp is not None) \
            else self.tcp_z_start
        z0 = float(self.rb.tcp_pose()[0][2])
        # ③ 위아래 · 회전 · 그리퍼
        self.ctl.step([0.0, 0.0, float(a[1]), float(a[2]), 0.0], grip_angle=self.width_to_angle(target_w))
        self.t += 1
        s = self._measure()
        self.last_grasped = s["grasped"]
        self.vz = (float(s["tcp"][2]) - z0) / self.ctl.dt

        rew = 0.0
        terminated = truncated = success = False

        self._lost_before_lift = False
        # ---- 단계 ----
        if self.stage == 0:
            if s["grasped"]:
                self.grasp_steps += 1
                if self.grasp_steps == 1:
                    self._first = (s["rel"], float(s["tcp"][2]),
                                   self.contact_width(max(self.p_top - s["tip"], 0.0)))
                if self.grasp_steps >= 3:
                    rew = self._once("grasp", rew)
                    self.rel_grasp, self.tcp_z_grasp, self.w_ref = self._first
                    self.stage = 1
            else:
                self.grasp_steps = 0
        if self.stage >= 1 and s["grasped"]:
            self.max_slip = max(self.max_slip, 1000 * float(np.linalg.norm(s["rel"] - self.rel_grasp)))
            self.max_tilt = max(self.max_tilt, s["tilt"])
        lift_ok = (self.lift_target - V5_TARGET_TOL) if self.v5 else LIFT_OK
        if self.stage == 1 and s["grasped"] and s["lift"] >= lift_ok:
            rew = self._once("lift", rew)
            # 중앙 잡기 보너스 (진짜 중앙 기준, 시뮬만 앎): 가까울수록 많이 (사용자 결정)
            true_axis = np.array([math.cos(self.true_yaw), math.sin(self.true_yaw)])
            off = abs(float((s["tcp"][:2] - self.true_xy) @ true_axis))
            self.center_off = off
            k = max(0.0, 1.0 - off / (CENTER_BONUS_RANGE * self.true_size[0]))
            if k > 0 and not self.v6:                     # v6: 중앙 보너스 없음 (중앙은 기울기 · 미끄러짐으로 스스로 배움)
                rew = self._give("center", R["center"] * k, rew)
            self.stage = 2
        if self.stage == 2:
            in_band = (abs(s["lift"] - self.lift_target) <= V5_TARGET_TOL) if self.v5 else (s["lift"] >= LIFT_OK)
            self.hold = self.hold + 1 if (s["grasped"] and in_band) else 0
            if self.hold >= HOLD_MID1:
                rew = self._once("hold1", rew)
            if self.hold >= HOLD_MID2:
                rew = self._once("hold2", rew)
            if self.hold >= HOLD_STEPS:
                rew = self._once("success", rew)
                if self.max_slip < STABLE_SLIP_MM and self.max_tilt < STABLE_TILT_DEG:
                    rew = self._once("stable", rew)
                success = terminated = True

        # ---- 진행 보상 ----
        phi = self._progress(s)
        rew = self._give("shaping", phi - self.phi, rew)
        self.phi = phi

        # ---- 실패 ----
        if self.stage >= 1 and not terminated:
            self.lost = 0 if s["grasped"] else self.lost + 1
            if self.stage == 2 and self.lost >= 3:
                rew = self._give("drop_late", R["drop_late"], rew)
                terminated = True
            elif self.stage == 1 and self.lost >= 5 and s["lift"] > 0.005:
                rew = self._give("drop", R["drop"], rew)
                terminated = True
            elif self.stage == 1 and self.lost >= 5:             # 바닥에서 놓음 → 다시 잡기 전으로 (= 실패한 시도)
                self._lost_before_lift = True
                self.stage, self.grasp_steps, self.rel_grasp = 0, 0, None
                self.max_slip, self.max_tilt = 0.0, 0.0
                self.phi = self._progress(s)
            if (s["grasped"] and s["lift"] >= HOLD_BONUS_LIFT and self.grasp_bonus < GRASP_BONUS_MAX
                    and not terminated):                          # 들린 상태에서만 (작업대 위 버티기로는 점수 없음)
                self.grasp_bonus += 1
                rew = self._give("holding", R["holding"], rew)
        if not terminated and (s["tilt"] > TILT_FAIL_DEG or s["push"] > PUSH_FAIL_M):   # 넘어짐 · 밀림
            rew = self._give("knock", R["knock"], rew)
            terminated = True

        # ---- 잡기 시도 실패 ----
        if not terminated:
            failed = self._lost_before_lift
            w_item = 1000 * self.contact_width(max(self.p_top - s["tip"], 0.0))
            if self.stage == 0:
                if self.need_open:                                # 놓친 뒤 한 번 열어야 새 시도
                    self.need_open = target_w < w_item + ATTEMPT_OPEN_MM
                elif not self.in_attempt and target_w <= w_item - ATTEMPT_CLOSE_MM:
                    self.in_attempt = True
                elif self.in_attempt and target_w >= w_item + ATTEMPT_OPEN_MM:
                    self.in_attempt, failed = False, True          # 못 잡고 다시 엶
            else:
                self.in_attempt = False                           # 잡기 성공 → 시도 끝
            if self.stage == 0 and self.in_attempt and not s["grasped"]:
                rew = self._give("bad_close", BAD_CLOSE, rew)     # 닫았는데 제대로 못 잡은 채 → 열고 다시 시도하게
            if failed:
                self.fails += 1
                self.need_open = self._lost_before_lift
                rew = self._give("grasp_fail", FAIL_STEP * self.fails, rew)
                if self.fails >= MAX_FAILS:
                    rew = self._give("give_up", R["give_up"], rew)
                    terminated = True

        # ---- 벌점 ----
        if s["grasped"]:
            w_ref = self.w_ref if self.w_ref is not None else self.contact_width(max(self.p_top - s["tip"], 0.0))
            if s["width"] < 1000 * w_ref - CRUSH_MM:
                rew = self._give("crush", self.penalty_scale * R["crush"], rew)
        if s["deep"]:
            rew = self._give("deep", R["deep"], rew)
        if s["table"]:
            rew = self._give("table", R["table"], rew)
        if self.stage >= 1 and s["grasped"] and s["tilt"] > TILT_WARN_DEG:
            rew = self._give("tilt", R["tilt"], rew)
        if self.v5:
            if self.stage == 2:                                   # ① 유지 중 물품 움직임
                qv = self.d.qvel[self.item_dof:self.item_dof + 6]
                v, w = float(np.linalg.norm(qv[:3])), float(np.linalg.norm(qv[3:]))
                if v > V5_STILL_DEAD_V or w > V5_STILL_DEAD_W:
                    rew = self._give("still", V5_STILL_K * min(1.0, v / V5_STILL_V + w / V5_STILL_W), rew)
            rew = self._give("smooth", V5_SMOOTH_K * float(np.mean((a - self.prev_action) ** 2)), rew)   # ②
        rew = self._give("time", R["time"], rew)
        if not terminated and self.t >= MAX_STEPS:
            rew = self._give("timeout", R["timeout"], rew)
            truncated = True

        self.prev_action = a
        info = {"stage": self.stage, "success": success, "product": self.pid, "target_w": target_w,
                "mass": self.mass, "friction": self.friction, "penalty_scale": self.penalty_scale,
                "center_off_mm": None if self.center_off is None else 1000 * self.center_off,
                "lift_target": self.lift_target}
        if terminated or truncated:
            info["episode_rewards"] = dict(self.episode_rewards)
        return self._obs(s), float(rew), terminated, truncated, info
