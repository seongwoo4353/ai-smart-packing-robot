# rl_stack — 물품 잡기 강화학습 (MuJoCo + PPO) · shin

> 작성 2026-12-03. Doosan M0609 + OnRobot RG2 로 과자 5종을 잡아 5cm 들고 3초 버티는 정책을 MuJoCo 에서 학습하고, 실물에서 실행하는 코드.
> 버전별 기록: `history/history_제어/shin_RL/` (v1 ~ v6). 코드 조각 첫 줄의 `파일:줄번호` 는 이 문서를 만든 시점 기준.

## 먼저 볼 것 (읽는 순서)

| 순서 | 파일 | 왜 보나 | 핵심 위치 |
|:-:|---|---|---|
| ⭐1 | `envs/grasp_env.py` | **게임 규칙 전부** (State · 행동 · 보상 · 벌점 · 성공 판정). 맨 위 설명문 + 상수만 읽어도 설계가 보임 | 파일 맨 위 docstring, `R = dict(...)`, `V5_* · V6_*` 상수, `_obs`, `step`, `reset` |
| ⭐2 | `train/train_lift.py` | 학습 실행 (PPO 설정 · 이어서 학습 · 자동 커리큘럼 · 저장) | `PPO("MlpPolicy", ...)`, `class Curriculum`, `--resume` 처리 |
| ⭐3 | `real/run_policy_real.py` | 실물 실행 (YOLO 인식 → 정책으로 집기). 시뮬 State 를 실물 값으로 똑같이 만드는 부분 | `class Episode` (`obs`, `grasp_ok`, `update`), `run_episode` |
| 4 | `envs/check_grasp_env.py` | 규칙 스크립트 = 비교 기준 (강화학습이 이걸 넘어야 의미) | `scripted` |
| 5 | `envs/watch_lift.py` | 학습한 정책을 MuJoCo 창으로 보기 | `main` |
| 6 | `sim/scene.py` · `sim/robot.py` · `sim/tcp_controller.py` | 장면(로봇 · 물품 · 무게) · IK · TCP 한 스텝 이동 | `MASS_KG`, `build_grasp_scene`, `TcpController.step` |
| 7 | `tools/compute_com.py` · `tools/calib_rg2.py` | 무게중심 계산 · 그리퍼 폭↔손끝 길이 보정 (한 번 돌려 assets/*.json 생성) | `manual_tip_len` (실물 RG2 식) |
| - | `real/policy_numpy.py` | PyTorch 없이 정책 실행 (실물 PC 용) | `NumpyPolicy.act` |

**모델:** `models/ppo_lift.zip` (v6 최종, 100만 스텝, 시험 모드 20/20 성공) · `real/policy_v6.npz` (같은 정책을 numpy 로 내보낸 것)

**환경:** 학습 · 시뮬은 `~/rl_venv` (mujoco · gymnasium · stable-baselines3), 실물은 `~/yolo_venv` (ultralytics · pymodbus · ROS 2).
`envs` · `sim` · `train` 을 패키지로 쓰므로 **항상 `rl_stack` 폴더에서** `-m` 으로 실행.

---

# 1부. 강화학습 (v6)

## 1. 과제 한 줄 요약
관찰 자세(카메라 촬영 위치)에서 인식한 물품 위, **길이 중 무작위 지점**으로 규칙 이동 → 정책이 **앞뒤 · 위아래 · 그리퍼 폭**을 조절해
잡고 **5cm 들어 3초(45스텝) 유지**하면 성공. 물품 5종(오레오 · 다이제 · 초코송이 · 초코비 · 초코픽), 매 판 위치 · 방향 무작위.

## 2. 최종 설계 (v6)

| 구분 | 내용 |
|---|---|
| **행동 (3)** | ① 물품 길이 방향 앞뒤 ×8mm (잡기 전만) ② 위아래 ×8mm ③ 그리퍼 목표 폭 0~104mm. **회전 없음** |
| **State (26)** | 물품 종류(6) · 인식 크기(3) · DB 무게 · 손끝−윗면 높이 · 위아래 속도 · 길이 방향 위치 · 폭 방향 벗어남 · 그리퍼−물품 각도 sin/cos · 그리퍼 폭 · (폭−인식 폭) · 잡힘 · 유지 단계 · 유지 진행도 · 직전 행동(3) · 실패 횟수 · **목표까지 남은 높이** |
| **시작** | 길이 ±40% 중 무작위 지점, 열린 손끝이 윗면 3cm 위, 그리퍼 각도는 "열린 그리퍼에 들어가는 범위" 안 무작위 (오레오 ±11.7°, 초코송이 ±4.8°, 원형 · 육각 ±90°) |
| **성공** | 잡고 → 목표 5cm ± 1cm → 45스텝 유지 |
| **보상** | 잡기 +2, 들기 +5, 1초 +3, 2초 +3, 성공 +50, 안정 +10, 진행도 보상, 들린 채 잡고 있기 +0.05/스텝. **중앙 보너스 없음(v6)** |
| **벌점** | 부서짐(폭 < 인식 폭 −2mm) −0.2/스텝 × 커리큘럼, 쓰러뜨림 −20, 들다 놓침 −5, 유지 중 놓침 −15, 실패 k번째 −2k, 3번 실패 포기 −10, 유지 중 흔들림 · 행동 급변 벌점, 시간 −0.01/스텝, 시간 초과 −5 |
| **하드 제한** | 손끝은 작업대 3mm 위까지, 안 잡았으면 시작 높이 위로 못 감, 잡은 뒤 +15cm 까지 |
| **숨김(시뮬만 앎)** | 진짜 위치 · 방향, 무게 ×0.9~1.3, 마찰 0.5~1.0, 인식 오차(위치 ±5mm, 방향 ±5°, 크기 ±2mm) |

### 보상 · 벌점 값
```python
# ws/src/rl_stack/envs/grasp_env.py:155
R = dict(grasp=2.0, lift=5.0, hold1=3.0, hold2=3.0, success=50.0, stable=10.0, holding=0.05, center=5.0,
         drop=-5.0, drop_late=-15.0, knock=-20.0, crush=-0.2, deep=-0.1, table=-0.1, tilt=-0.05,
         time=-0.01, timeout=-5.0, give_up=-10.0)
# 잡기 시도 실패 (사용자 결정): 물품 폭 이하로 닫았다가 못 잡고 다시 엶, 또는 잡았다가 들기 전에 놓침 → 실패 1회
FAIL_STEP = -2.0           # k 번째 실패 벌점 = FAIL_STEP × k  (−2, −4, −6 …: 계속 실패할수록 커짐)
MAX_FAILS = 3              # 이만큼 실패하면 포기로 보고 종료 (+ give_up)
ATTEMPT_CLOSE_MM = 1.0     # 목표 폭 ≤ 물품 폭 − 이 값 → 잡기 시도 시작
ATTEMPT_OPEN_MM = 10.0     # 목표 폭 ≥ 물품 폭 + 이 값 → 다시 엶 (시도 끝)
```

### v5 · v6 설정값
```python
# ws/src/rl_stack/envs/grasp_env.py:74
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
```

## 3. 핵심 코드 — 환경 (`grasp_env.py`)

### 3-1. "잡을 수 있는 각도" 계산 (시작 그리퍼 방향)
비스듬히 본 폭 `길이·sinθ + 폭·cosθ` 가 최대 열림 − 8mm 이하인 최대 θ.
```python
# ws/src/rl_stack/envs/grasp_env.py:285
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
```

### 3-2. 시작 방향 (v6: 진짜 방향 기준, 잡을 수 있는 범위 안 무작위)
```python
# ws/src/rl_stack/envs/grasp_env.py:498
if self.v6:                                      # 잡을 수 있는 각도 안에서만 어긋남 (진짜 방향 기준)
    ym = self.yaw_max()
    yaw0 = self.true_yaw + math.pi / 2 + float(rng.uniform(-ym, ym))
else:
    yaw0 = self.p_yaw + math.pi / 2 + float(rng.uniform(-START_YAW_OFF, START_YAW_OFF))
_, R_now = self.rb.tcp_pose()                    # 180° 대칭 → 지금 방향에서 가까운 쪽
```

### 3-3. 행동 → 그리퍼 폭, 남은 높이, State 26칸
```python
# ws/src/rl_stack/envs/grasp_env.py:412
def _remain(self):
    """v6: 목표까지 남은 높이 (m, 음수 = 더 올려야 함). 실물도 아는 값: 잡은 순간 TCP 높이 기준 지금 TCP 높이."""
    if self.rel_grasp is None:
        return -self.lift_target
    up = float(self.rb.tcp_pose()[0][2]) - self.tcp_z_grasp
    return float(np.clip(up - self.lift_target, -3 * 0.05, 3 * 0.05))
```

```python
# ws/src/rl_stack/envs/grasp_env.py:419
def action_to_width(self, a_grip):
    """그리퍼 행동 [-1, 1] → 목표 폭 mm. 0 ~ 최대 열림 (v6 + V6_GRIP_LIMIT 이면 인식 폭 − 10mm ~ 최대 열림)."""
    lo = self.w_cmd_min if (self.v6 and V6_GRIP_LIMIT) else 0.0
    return lo + (float(a_grip) + 1.0) / 2.0 * (self.w_open - lo)
```

```python
# ws/src/rl_stack/envs/grasp_env.py:428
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
```

### 3-4. 한 스텝: 행동 적용 + 하드 제한
```python
# ws/src/rl_stack/envs/grasp_env.py:553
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
    ...
```

### 3-5. 진행도 보상 Φ (가까워진 만큼 +, 멀어지면 −)
```python
# ws/src/rl_stack/envs/grasp_env.py:403
def _progress(self, s):
    if self.stage == 0:
        p = (self.tip_start - s["tip"]) / max(self.tip_start - self.tip_goal, 1e-6)
    elif self.stage == 1:
        p = s["lift"] / (self.lift_target if self.v5 else LIFT_OK)
    else:
        p = self.hold / HOLD_STEPS
    return K_SHAPE * (sum(STAGE_W[:self.stage]) + STAGE_W[self.stage] * float(np.clip(p, 0.0, 1.0)))
```

## 4. 핵심 코드 — 학습 (`train_lift.py`)

### 4-1. PPO 설정 (MlpPolicy 64×64 tanh, CPU, 환경 6개 병렬)
```python
# ws/src/rl_stack/train/train_lift.py:216
model = PPO("MlpPolicy", venv, n_steps=512, batch_size=256, n_epochs=10, learning_rate=3e-4,
            gamma=0.99, gae_lambda=0.95, clip_range=0.2, ent_coef=args.ent_coef, seed=args.seed,
            policy_kwargs=dict(log_std_init=args.log_std_init),
            tensorboard_log=str(LOGS), verbose=1 if args.verbose else 0)
```

### 4-2. 자동 커리큘럼 (부서짐 벌점 0 → 1)
```python
# ws/src/rl_stack/train/train_lift.py:125
class Curriculum(BaseCallback):
    """자동 커리큘럼: 학습 진행률 p 에 따라 모든 환경의 벌점 비율을 바꿈.
    p < start → 0, start ~ end → 0 에서 1 로 직선 증가, p > end → 1 (최종 규칙)."""

    def __init__(self, total_steps, start, end):
        super().__init__()
        self.total, self.start, self.end = total_steps, start, end
        self.shown = -1.0

    def scale(self):
        p = self.num_timesteps / self.total
        return float(np.clip((p - self.start) / max(self.end - self.start, 1e-9), 0.0, 1.0))

    def _on_rollout_start(self) -> None:
        x = self.scale()
        self.training_env.env_method("set_penalty_scale", x)
        self.logger.record("curriculum/penalty_scale", x)
        if x - self.shown >= 0.1 or (x == 1.0 and self.shown < 1.0):
            print(f"[커리큘럼] {self.num_timesteps:>7d}스텝: 부서짐 벌점 비율 {x:.1f}", flush=True)
            self.shown = x

    def _on_step(self) -> bool:
        return True
```

### 4-3. 실행 명령
```bash
cd ~/project/cobot2/ws/src/rl_stack
# 처음부터 (v6, 부서짐 벌점은 30%~60% 구간에서 0→1)
env -u PYTHONPATH ~/rl_venv/bin/python -m train.train_lift --env v6 --steps 2000000 --ent-coef 0.005
# 이어서 (Ctrl+C 하면 models/ppo_lift_interrupted.zip 자동 저장)
env -u PYTHONPATH ~/rl_venv/bin/python -m train.train_lift --resume models/ppo_lift_interrupted.zip --steps 1000000 --curriculum none
# 보기 · 평가
env -u PYTHONPATH ~/rl_venv/bin/python -m envs.watch_lift --policy models/ppo_lift.zip --episodes 10
env -u PYTHONPATH ~/rl_venv/bin/python -m train.train_lift --eval-only
env -u PYTHONPATH ~/rl_venv/bin/python -m envs.check_grasp_env --env v6     # 규칙 스크립트 기준선
```

## 5. 핵심 코드 — 실물 실행 (`real/run_policy_real.py`)

흐름: 관찰 자세 → YOLO 인식(종류 · 중심 · 길이 방향 · 윗면) → 규칙 이동(시작 지점) → **정책 1스텝 = movel 1번 + 그리퍼** 반복 → 성공/실패.
State 26칸은 시뮬 `_obs` 와 **같은 값**이 되도록 만들었음 (검사: 차이 0). 손끝 길이만 실물 RG2 식.

### 5-1. 실물 손끝 길이 (시뮬 손가락은 약 24mm 더 김)
```python
# ws/src/rl_stack/real/run_policy_real.py:111
def real_tip_len_m(w_mm):
    """실물 RG2: 플랜지 → 손끝 (m). OnRobot 매뉴얼 식 (tools/calib_rg2.manual_tip_len), 닫힘 206mm."""
    h = lambda x: math.sqrt(55 ** 2 - ((min(max(x, 0.0), 110.0) - 4.6) / 2) ** 2)
    return (206.0 + h(w_mm) - h(0.0)) / 1000.0
```

### 5-2. 그리퍼 방향 → 두산 posx 자세
```python
# ws/src/rl_stack/real/run_policy_real.py:100
def down_orient_deg(yaw, c_now_deg):
    """TCP x 가 yaw 방향이고 아래를 보는 posx 자세 [A, B, C] (deg).
    Rz(A) Ry(180) Rz(C) 의 수평 방향은 A − C − 180 → A = 180 고정 (관찰 자세와 같음), C = −yaw.
    손가락은 앞뒤 대칭 → C 와 C ± 180 중 지금 C 에 가까운 쪽."""
    c = -math.degrees(yaw)
    c = c_now_deg + ((c - c_now_deg + 180.0) % 360.0 - 180.0)
    if abs(c - c_now_deg) > 90.0:
        c -= math.copysign(180.0, c - c_now_deg)
    return [180.0, 180.0, c]
```

### 5-3. 실물 "잡힘" 판정 + State
```python
# ws/src/rl_stack/real/run_policy_real.py:156
def grasp_ok(self, gripped_flag, tcp_z, w_mm):
    """실물 '잡힘' = RG2 잡힘 감지 + 손끝이 물품 윗면 5mm 아래 + 폭 ≤ 물품 폭 + 3mm.
    윗면은 잡은 뒤엔 같이 올라감 (처음 윗면 + 잡은 뒤 TCP 상승) — 시뮬도 물품의 지금 윗면 기준."""
    top = self.p_top + (max(0.0, tcp_z - self.first_z) if (self.grasp_steps > 0 or self.stage >= 1) and self.first_z is not None else 0.0)
    tip = self.tip_z(tcp_z, w_mm)
    return bool(gripped_flag and tip <= top - GRASP_MIN_DEPTH
                and w_mm <= 1000 * self.contact_width(max(top - tip, 0.0)) + 3.0)
```

```python
# ws/src/rl_stack/real/run_policy_real.py:169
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
```

### 5-4. 정책 루프
```python
# ws/src/rl_stack/real/run_policy_real.py:531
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
```

### 5-5. PyTorch 없이 정책 실행 (numpy)
```python
# ws/src/rl_stack/real/policy_numpy.py:23
class NumpyPolicy:
    def __init__(self, path):
        z = np.load(path, allow_pickle=False)
        self.W = [z[f"w{i}"] for i in range(3)]
        self.b = [z[f"b{i}"] for i in range(3)]
        self.meta = json.loads(str(z["meta"]))
        self.obs_dim = int(self.W[0].shape[1])

    def act(self, obs) -> np.ndarray:
        x = np.asarray(obs, dtype=np.float32).reshape(-1)
        if x.shape[0] != self.obs_dim:
            raise ValueError(f"State 크기 {x.shape[0]} ≠ 정책 입력 {self.obs_dim}")
        h = np.tanh(self.W[0] @ x + self.b[0])
        h = np.tanh(self.W[1] @ h + self.b[1])
        return np.clip(self.W[2] @ h + self.b[2], -1.0, 1.0).astype(np.float32)
```

```bash
# 실물 실행 (sodreal + realsense 켠 뒤, 유선랜이 192.168.1.x 여야 로봇 · 그리퍼 연결됨)
source ~/yolo_venv/bin/activate
cd ~/project/cobot2/ws/src/rl_stack
python3 real/run_policy_real.py --step      # 첫 시험: 스텝마다 Enter
```

## 6. 학습 기록 · 배운 점

| 버전 | 바꾼 것 | 결과 |
|---|---|---|
| v4 | 5종 · 무작위 위치/방향 · 회전 행동 · 중앙 보너스 | 회전을 거의 안 배움 → 오레오 넓은 쪽으로 잡다 실패 |
| v5 | + 목표 높이 3~12cm(State) · 유지 중 흔들림 · 행동 급변 벌점 | 200만 스텝 40% (목표 높이를 거꾸로 씀: 높을수록 덜 듦) |
| v6-a | 회전 없음 · 잡을 수 있는 각도 시작 · 중앙 보너스 제거, 커리큘럼 없음 | 공중에서 오므리고 버티기 (아예 안 내려감) |
| v6-b | + 커리큘럼 | 잡기는 배움, 들기 30% · 성공 10% (목표 높이 역전) |
| v6-c | + 목표 5cm 고정 · 남은 높이 State · 그리퍼 범위 제한 | 80만 스텝 동안 "열고 떠 있기" (제한 때문에 우연히 잡히는 경험이 없음) |
| **v6 최종** | 그리퍼 제한 끔(0~104mm), ent_coef 0.005, 60만 이후 벌점 바로 1 | **60만 스텝 학습 성공률 90%+, 100만 스텝 시험 모드 20/20** |

- 벌점이 크면 "아예 안 하기"로 굳는다 → 자동 커리큘럼(벌점 0에서 시작).
- 판정에 빈틈이 있으면 꼼수가 나온다 (확 들고 놓기, 미끄러뜨려 내려놓기, 윗모서리 꼬집기) → 판정을 실제 물리 기준으로.
- "남은 높이"처럼 **실물도 아는 값을 계산해서 주는 것**은 정답 힌트가 아니라 정보. 정책이 스스로 빼기를 못 배우는 경우가 많음.
- 행동 범위를 좁히면(그리퍼 제한) 초반 무작위 행동이 바뀌어 **첫 성공 경험 자체가 사라질 수 있음**.
