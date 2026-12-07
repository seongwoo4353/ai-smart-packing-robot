"""강화학습 점수 규칙 한 곳 (2026-12-01, v3 2026-12-02). 가상 학습과 실제 로봇이 같은 점수를 쓴다. ROS · torch 없이 동작.

점수(raw)는 아래 값 그대로 기록하고, 배울 때는 SCALE 로 나눈다.
지켜지는 것: 실패한 물건 <= -5 < 0 <= 성공한 물건. 실패한 물건은 배치 · 순서 · 평평 · 완료 점수를 받지 않는다.

팀 점수 기준 (요구사항 그대로)
  큰 물건부터 넣음 +5 / 어김 -5 (부피로 판단)            ORDER
  CV 로 본 평평함 +5 / 아님 -5                           FLAT
  상자 맨 밑 격자 1칸 채울 때마다 +1, 비면 -1 (J5)       FLOOR_CELL_MM 격자, CV 로 잰 칸 (기본은 계획 칸)
  상자에 걸린 1초당 -1                                    STUCK_PER_S
  집기: 아예 못 잡음 -15 · 잡았다 놓침 -10 · 찌부러짐 -5  GRASP
  놓은 뒤 인식 실패 -5 (3회면 강제 종료 -10)              UNSEEN · FORCED
  작업 멈춤 -5 (2회면 강제 종료 -10)                      STOPPED · FORCED
  CV 로 본 결과가 계획과 다른 만큼 -5 x (1 - 겹침)        COMPARE
  상자에 안 들어가 못 담은 물건 1개당 -5                  LEFT (마지막 선택에 붙어 앞 선택까지 전해짐: 공간을 덜 쓰는 배치를 배움)

v3 에서 정한 것 (2026-12-02, 196 에포크 결과 검토)
  LOAD 5 -> 10: 순서 -5 와 평평 -5 를 같이 받아도 성공이 0 아래로 잘리지 않게 (잘리면 나쁜 자리끼리 구분 못 함)
  바닥 칸: 최대 대비 비율 -> 칸 수. 격자 1칸 = 30 mm (물건 하나 바닥에 놓으면 약 +4 ~ +16, 순서 · 평평 ±5 와 비슷한 크기)
  J4(감싸는 부피 증가, 상자 부피 대비 0 ~ 1) 는 같은 바닥일 때 가르는 작은 값 (최대 -2)
  완료 점수(+2 + 5 x 기준 대비 개선 - 비교 벌점)는 마지막 물건이 아니라 담은 물건 모두에 나눠 준다
"""
from __future__ import annotations

SCALE = 5.0
LOAD = 10.0                # 담김 (성공 점수의 바닥. 순서 -5 · 평평 -5 를 받쳐 줌)
ORDER = 5.0                # 큰 물건부터 넣음 +, 어김 -
FLAT = 5.0                 # 평평하게 놓임 +, 아님 - (상자를 못 보면 0)
FLOOR_CELL_MM = 30.0       # 바닥 점수 격자 1칸 (요구사항: 1칸 채우면 +1, 비면 -1)
GRID_MM = 5.0              # 계획 · CV 가 바닥을 세는 칸 (phase2.REWARD_CELL_MM · epoch_view.CELL)
J4 = 2.0                   # 감싸는 부피 증가(상자 부피 대비) 1 당 감점
DONE = 2.0                 # 주문을 실제로 다 담음
OBJECTIVE = 5.0            # 기준 배치(기존 알고리즘) 대비 개선 1 당 점수
FAIL = 5.0                 # 실패의 최소 벌점
GRASP = {"missed": 15.0, "dropped": 10.0, "crushed": 5.0}      # 아예 못 잡음 · 잡았다 놓침 · 찌부러짐
STUCK_PER_S = 1.0          # 상자에 걸린 1초당
UNSEEN = 5.0               # 놓은 뒤 인식이 안 됨
STOPPED = 5.0              # 작업이 멈춤
FORCED = 10.0              # 강제 종료 (멈춤 2회 · 인식 실패 3회)
COMPARE = 5.0              # CV 로 본 배치가 계획과 다른 만큼 (1 - 겹침 비율)
FOOT_DIFF = 1.0            # CV 로 본 바닥 면적이 계획과 다른 30 mm 칸 1칸당 감점 (2026-12-02, 넘어뜨린 뒤 · 밀린 뒤 자리 확인)
FOOT_DIFF_MAX = 5.0        # 한 물건 최대 감점 (CV 잡음 · 둘레 번짐 약 1칸은 FOOT_TOL 로 뺌)
FOOT_TOL = 1.0             # 이 칸 수(30 mm 칸)까지는 차이로 보지 않음 (CV 판정 잡음, 2026-12-02 시뮬 120 에포크: 둘레 약 1칸)
LEFT = 5.0                 # 상자에 다 안 들어가 계획조차 못 한 물건 1개당 (2026-12-02, 다 못 담는 조합도 학습: 더 많이 담는 쪽으로)
MAX_STOPS, MAX_UNSEEN = 2, 3
STACK_HEAVY = 5.0          # 2026-12-02: 무거운 물건을 더 가벼운 물건 위에 올림 (찌그러짐 · 무너짐)
RETRY = 2.0                # 2026-12-02: 같은 물건을 다시 집은 1번당 (바뀐 위치로 다시 집기, 최대 pack.verify_retry_max)
MOVED = 5.0                # 2026-12-02: 담긴 물건이 계획 자리에서 벗어남 (CV 계획 자리 칸 비율 < SPOT_OK)
SPOT_OK = 0.6              # 계획한 바닥 칸 중 이 비율 이상에 물건이 보이면 제자리
ROLL_MULT = 2.0
SPOT_MIN_H_MM = 20.0       # 2026-12-03: 이보다 얇은 물건(마이쮸 12 mm)은 CV 칸 판정(8 mm 이상 · 경계 깎음)으로 잘 안 보여 자리 감점 안 함            # 눕힌 원통이 자리를 벗어나면 (굴러감) MOVED × 이 값
VERSION = "item_v6"        # v6 (2026-12-03): 점수 계산은 v4 와 같음. v5(누운 물건 집기 · 건너뛰기 · 상자 고정) + 조합 기준(A) · 로컬 기록 학습(①②)
# 이어서 쓰는 점수 규칙: 점수 계산이 같아 가치망을 새로 시작하지 않고, 이 버전들의 기록도 같이 배운다 (DB 에는 VERSION 으로 따로 저장)
LINKED = ("item_v6", "item_v5", "item_v4")

# 실패 원인: 정책이 고른 것(순서 · 자리)으로 생긴 실패 = 정책 탓 (가중치 1). 외부 원인은 정책과 관련된 만큼만 가중치로 배운다.
EXTERNAL_GRASP = ("missed", "dropped", "crushed")        # 집는 자세 · 힘은 정책이 고르지 않음 (집는 순서 · 옆 물건 간섭은 관련 있음)
# 외부 원인 실패의 학습 가중치 w (2026-12-02). 학습 목표 = w x 벌점 + (1 - w) x 그 자리 예상 점수.
#   w = 0: 배우지 않음 (그 자리에서 끊고 예상 점수로 이음), w = 1: 일반 PPO (정책 탓과 같음)
#   주입한 멈춤 · IK · 사람 정지 = 선택과 무관 → 0 (넣어도 평균은 같고 흔들림만 커짐)
#   아예 못 잡음 0.5 (15 mm 간격: 집는 순서 · 옆 물건 간섭), 잡았다 놓침 · 찌부러짐 0.3 (물건 · 순서에 약간 관련)
#   확률을 강제로 내리는 장치(push_failed · lower_failed · 실패 기억)에는 w 와 상관없이 넣지 않는다 (기대값이 아니라 늘 내려서 치우침)
#   작업대 물건이 넘어짐(tipped, 시뮬 정답으로 앎) 0.3: 집는 방법 탓이지만 순서 · 간격(옆 물건)에 약간 관련
EXTERNAL_WEIGHT = {"abort": 0.0, "ik": 0.0, "stopped": 0.0, "missed": 0.5, "dropped": 0.3, "slip": 0.3, "crushed": 0.3, "tipped": 0.3,
                   "cv_miss": 0.0, "skipped": 0.0}
# 주입한 고장이 없는데 못 잡음 · 놓침 (시뮬이 faults=[] 로 알려 줌, 2026-12-02): 집기 물리 탓이지만 그 물건을 먼저 고른 순서가
# 주문을 끝내므로 순서 정책(actor_a)은 온전히 배운다 (자리 선택은 실행 안 돼 real_rl_update.before_box 로 순서만 배움).
# 실제 로봇 결과는 faults 를 모르므로(키 없음) 이전처럼 EXTERNAL_WEIGHT.
PHYSICS_WEIGHT = 1.0   # skipped: 받쳐 줄 물건이 건너뛰어져 시도 안 함       # cv_miss: 시뮬 정답으론 담겼는데 CV 가 못 봄 (인식 탓)


def order_ok(volume, choosable):
    """지금 놓을 수 있는 물건 중 가장 큰 것을 골랐는지 (못 놓는 물건은 세지 않는다)."""
    return volume >= max(choosable) - 1e-6


def floor_points(grid_cells):
    """바닥 칸 증가(GRID_MM 칸 수) → 점수. FLOOR_CELL_MM 격자 1칸 = 1점."""
    return float(grid_cells) * GRID_MM ** 2 / FLOOR_CELL_MM ** 2


def placement_points(floor_cells, j4_gain):
    """floor_cells: 바닥 칸 증가 (GRID_MM 칸 수, 계획 또는 CV). j4_gain: 상자 부피 대비 감싸는 부피 증가."""
    return floor_points(floor_cells) - J4 * j4_gain


def moved_penalty(spot, roll=False, height_mm=None):
    """CV 로 본 계획 자리 칸 비율(spot, 0~1) → 감점. SPOT_OK 이상이면 0, 0 이면 MOVED (눕힌 원통은 × ROLL_MULT). 못 보면 0.
    height_mm: 놓인 높이. SPOT_MIN_H_MM 보다 얇으면 0 (CV 로 판정할 수 없음)."""
    if spot is None or (height_mm is not None and float(height_mm) < SPOT_MIN_H_MM):
        return 0.0
    miss = max(0.0, SPOT_OK - float(spot)) / SPOT_OK
    return MOVED * miss * (ROLL_MULT if roll else 1.0)


def loaded_order(volumes, loaded):
    """순서 점수를 상자에 실제로 담긴 물건끼리만 (2026-12-02): k 번째가 그 뒤에 담긴 물건보다 작으면 -1, 아니면 +1.
    못 담은 물건(실패 · 건너뜀)은 비교에서 빠지므로, 어려운 물건을 뒤로 미뤄도 그 물건이 못 담기면 순서 감점이 없다."""
    out = []
    for k, (v, ok) in enumerate(zip(volumes, loaded)):
        later = [w for w, o in zip(volumes[k + 1:], loaded[k + 1:]) if o]
        out.append(1 if not ok or not later or v >= max(later) - 1e-6 else -1)
    return out


def foot_penalty(cv_cells, plan_cells):
    """CV 로 잰 바닥 칸 증가와 계획의 바닥 칸 증가(둘 다 5 mm 칸 수) 차이 → 감점 (0 ~ FOOT_DIFF_MAX).
    넘어뜨려 눕힌 물건 · 밀어 붙인 물건이 계획한 자리 · 면적대로 놓였는지 본다. 하나라도 없으면 0."""
    if cv_cells is None or plan_cells is None:
        return 0.0
    diff = max(0.0, floor_points(abs(cv_cells - plan_cells)) - FOOT_TOL)
    return min(FOOT_DIFF_MAX, FOOT_DIFF * diff)


def final_points(improvement, iou=None, use_iou=False):
    """다 담았을 때 주문 전체의 완료 점수. 담은 물건 수로 나눠 각 물건에 준다."""
    out = DONE + OBJECTIVE * improvement
    if use_iou and iou is not None:
        out -= COMPARE * (1 - iou)
    return out


def failed(outcome):
    return not outcome.get("loaded") or bool(outcome.get("grasp"))


def cause(outcome):
    """실패 원인: "external" (정책이 고를 수 없는 것) / "policy". 성공이면 None.
    outcome["cause"] 가 있으면 그것 (시뮬은 주입한 고장을 안다). 없으면 실패 종류로 정한다."""
    if not failed(outcome):
        return None
    if outcome.get("cause") in ("external", "policy"):
        return outcome["cause"]
    if outcome.get("grasp") in EXTERNAL_GRASP or outcome.get("stopped"):
        return "external"
    return "policy"


def learn_weight(outcome):
    """이 물건 결과를 정책 학습에 반영하는 비율. 성공 · 정책 탓 = 1, 외부 원인 = EXTERNAL_WEIGHT (여러 원인이면 가장 작은 값)."""
    if cause(outcome) != "external":
        return 1.0
    if outcome.get("faults") == [] and outcome.get("grasp") in ("missed", "dropped") and not outcome.get("stopped"):
        return PHYSICS_WEIGHT
    keys = list(outcome.get("faults") or []) + [outcome.get("grasp") or ""] + (["stopped"] if outcome.get("stopped") else [])
    w = [EXTERNAL_WEIGHT[k] for k in keys if k in EXTERNAL_WEIGHT]
    return min(w) if w else 0.0


def item_points(order, place, final=0.0, outcome=None, stack=0):
    """물건 하나의 점수(raw). order: +1 · -1, place: placement_points, final: 이 물건 몫의 완료 점수.
    outcome: 실제 결과. 없으면 가상 학습 (담기고 평평한 것으로 본다)."""
    o = outcome if outcome is not None else {"loaded": True, "flat": True}
    minus = STUCK_PER_S * float(o.get("stuck_s") or 0) + UNSEEN * int(o.get("unseen") or 0) + RETRY * int(o.get("retries") or 0)
    if failed(o):
        minus += GRASP.get(o.get("grasp") or "", 0.0 if (o.get("unseen") or o.get("stopped")) else FAIL)
        minus += FORCED if o.get("forced") else (STOPPED if o.get("stopped") else 0.0)
        return -max(minus, FAIL)
    flat = {True: FLAT, False: -FLAT}.get(o.get("flat"), 0.0)
    minus += STACK_HEAVY if stack < 0 else 0.0               # stack: -1 = 더 가벼운 물건 위에 올림 (phase2 trace)
    return max(0.0, LOAD + ORDER * order + flat + place + final - minus)


def epoch_points(points):
    """에포크 점수 (화면 · DB). 2026-12-02: 실패한 물건을 건너뛰고 다음 물건을 담게 되어, 성공한 물건 점수와 벌점을 모두 더한다.
    (학습은 물건별 점수로 하므로 이 합은 보고용)"""
    return sum(points)
