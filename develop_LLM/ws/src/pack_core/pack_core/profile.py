"""실행 환경별 시작값: 제안값을 그냥 넣지 않고 launch 인자 + robot_control robot.yaml 을 보고 판단한다.

  ros2 launch cobot2_bringup system.launch.py mode:=real host:=… arm:=true model_path:=…
  → judge(args, robot_cfg) → RunProfile
     overrides   조정 값 key → 판단한 시작값 (저장소 seed 의 value · default 를 바꿈)
     notes       항목마다 (제안값, 판단값, 이유)  — 바꾸지 않은 것도 '그대로 둔 이유' 를 남김
     warnings    실물에서 먼저 확인할 것
     workspace   작업 공간 (실물: robot.yaml safety 범위 + 평면도 홈으로 맞춘 작업대 평면)
     bounds/plan 자가 측정 안전 범위 · 계획

profile 이름: robot:=real → "real", 그 밖 → "sim". 저장소도 이 이름으로 따로 둔다 (가상에서 찾은 값이 실물 값을 덮지 않게).
ROS 없이 동작 (pytest).
"""
from __future__ import annotations

import math
import os
from dataclasses import dataclass, field, replace

from .calib.routine import CalibPlan, SafetyBounds
from .workspace import HOLES, WORKSPACE, Workspace, from_holes

PROFILES = ("sim", "real")


@dataclass(frozen=True)
class Note:
    key: str
    seed: float | str
    value: float | str
    reason: str

    @property
    def changed(self) -> bool:
        return self.seed != self.value


@dataclass
class RunProfile:
    name: str
    overrides: dict = field(default_factory=dict)
    notes: list = field(default_factory=list)
    warnings: list = field(default_factory=list)
    workspace: Workspace = WORKSPACE
    bounds: SafetyBounds = field(default_factory=SafetyBounds)
    plan: CalibPlan = field(default_factory=CalibPlan)
    fixed_camera: bool = True
    moves: bool = True                           # 로봇이 실제로 움직이는지 (dry_run 이면 False)
    unavailable_nodes: frozenset = frozenset()   # 이 환경에서는 없는 흐름도 노드 (화면에서 흐리게)

    def to_dict(self) -> dict:
        return {"name": self.name, "moves": self.moves, "fixed_camera": self.fixed_camera,
                "overrides": self.overrides, "warnings": self.warnings,
                "unavailable_nodes": sorted(self.unavailable_nodes),
                "notes": [{"key": n.key, "seed": n.seed, "value": n.value, "reason": n.reason, "changed": n.changed}
                          for n in self.notes],
                "workspace": {"x": [self.workspace.x_min, self.workspace.x_max],
                              "y": [self.workspace.y_min, self.workspace.y_max]}}


def truthy(v) -> bool:
    return str(v).strip().lower() in ("true", "1", "yes", "on")


def load_robot_yaml(path: str) -> dict:
    import yaml
    with open(os.path.expanduser(path), encoding="utf-8") as f:
        return yaml.safe_load(f) or {}


def _g(cfg: dict, dotted: str, default=None):
    cur = cfg
    for part in dotted.split("."):
        if not isinstance(cur, dict) or part not in cur:
            return default
        cur = cur[part]
    return cur


def profile_name(args: dict) -> str:
    robot = str(args.get("robot") or "").lower()
    if not robot:
        robot = {"real": "real", "sim": "virtual"}.get(str(args.get("mode") or "").lower(), "none")
    return "real" if robot == "real" else "sim"


def pick_time_estimate(cfg: dict, start_above_mm: float = 200.0) -> float:
    """고장 없을 때 물건 하나 '집기' 시간 추정 (s): 시작 높이에서 내려가 쥐기까지 (robot.yaml 속도로).

    내려가기 (start − slow_zone) / movel + slow_zone / slow → 그리퍼 settle → 들기 lift_slow / slow.
    손목 카메라 settle 은 움직이며 볼 때는 없지만 첫 장(시작 자세) 한 번은 멈춰서 찍음."""
    v = float(_g(cfg, "motion.movel_vel_mm_s", 50.0))
    slow = float(_g(cfg, "motion.slow_vel_mm_s", 20.0))
    zone = float(_g(cfg, "motion.slow_zone_mm", 30.0))
    lift = float(_g(cfg, "motion.lift_slow_mm", 20.0))
    settle = float(_g(cfg, "gripper.settle_s", 1.0))
    cam = float(_g(cfg, "vision.settle_s", 0.5))
    return (start_above_mm - zone) / v + zone / slow + settle + lift / slow + cam


def real_workspace(cfg: dict) -> tuple[Workspace, str]:
    """실물 작업 공간 = robot.yaml safety x · y 범위 (dsr_safe 가 이미 쓰는 값), 작업대 높이 = 평면도 홈 평면.

    평면도 홈 사각형(X 274~724, Y −227~224)만 쓰면 실제 놓을 자리(상자 2-1호 Y 74~319)와 마이쮸(Y −272)가 밖이라
    실물 작업을 못 한다 → 홈은 '높이 맞춤' 에만, 범위는 robot.yaml safety 에서."""
    holes = from_holes(HOLES)
    xs = _g(cfg, "safety.x_mm") or [holes.x_min, holes.x_max]
    ys = _g(cfg, "safety.y_mm") or [holes.y_min, holes.y_max]
    w = Workspace(float(xs[0]), float(xs[1]), float(ys[0]), float(ys[1]), holes.plane, holes.fit_rms_mm)
    return w, (f"robot.yaml safety X {xs[0]:g}~{xs[1]:g} · Y {ys[0]:g}~{ys[1]:g} (dsr_safe 와 같음). "
               f"평면도 홈 사각형만 쓰면 상자 2-1호(Y 74~319) · 마이쮸(Y −272) 가 밖이라 실물 작업 불가. "
               f"작업대 높이는 홈 18개 평면 (오차 {holes.fit_rms_mm:.2f} mm)")


def judge(args: dict, cfg: dict | None = None) -> RunProfile:
    """launch 인자(문자열 dict) + robot.yaml(dict) → RunProfile."""
    name = profile_name(args)
    if name == "sim":
        return RunProfile("sim", notes=[Note("profile", "sim", "sim", "robot:=real 아님 → 가상 · 에뮬레이터용 제안값 그대로")])
    cfg = cfg or {}
    p = RunProfile("real", workspace=WORKSPACE, fixed_camera=False)
    seed_b, seed_p = SafetyBounds(), CalibPlan()
    notes, ov, warn = p.notes, p.overrides, p.warnings

    # ---- 움직이는지
    p.moves = truthy(args.get("arm", "false"))
    notes.append(Note("arm", "false", str(p.moves).lower(),
                      "arm:=true → 제어 dry_run 아님, 로봇이 실제로 움직임" if p.moves
                      else "arm:=true 없음 → dry_run: 화면 흐름만, 자가 측정 · 실물 튜닝 안 함"))
    if not p.moves:
        warn.append("arm:=true 가 없어 로봇이 움직이지 않음 → 자가 측정 · 실물 튜닝은 못 함")

    # ---- 속도: launch vel · acc 는 control:=sim 에만 들어감 → 실물 속도는 robot.yaml motion
    movel = float(_g(cfg, "motion.movel_vel_mm_s", seed_b.speed_cap))
    slow = float(_g(cfg, "motion.slow_vel_mm_s", 20.0))
    cap = min(seed_b.speed_cap, movel)
    ov["safety.speed_cap"] = cap
    notes.append(Note("safety.speed_cap", seed_b.speed_cap, cap,
                      f"robot.yaml motion.movel_vel_mm_s {movel:g} (첫 시험 저속). launch vel:={args.get('vel', '30')} 은 "
                      "control:=sim(pack_sim_server) 에만 들어가 실물 속도와 무관 → 쓰지 않음"))
    stops = tuple(sorted({min(s, cap) for s in seed_p.stop_speeds} | {cap}))
    notes.append(Note("calib.stop_speeds", str(seed_p.stop_speeds), str(stops),
                      f"정지 거리 재는 속도를 속도 상한 {cap:g} 이하로"))

    # ---- 집기 시간 목표: 가상은 100 mm/s 로 6 s. 실물은 robot.yaml 속도로 다시 계산
    est = pick_time_estimate(cfg)
    t_target = float(math.ceil(est * 1.5))
    seed_t = 6.0
    ov["target.by_fault.none.time_mean_s"] = max(seed_t, t_target)
    notes.append(Note("target.by_fault.none.time_mean_s", seed_t, max(seed_t, t_target),
                      f"robot.yaml 속도(직선 {movel:g} · 천천히 {slow:g} mm/s, 그리퍼 settle "
                      f"{_g(cfg, 'gripper.settle_s', 1.0)} s)로 200 mm 위에서 쥐고 들기까지 약 {est:.1f} s → ×1.5 여유. "
                      "6 s 그대로면 실물 후보가 전부 '목표 못 지킴' 이 되어 튜너가 움직이지 못함"))

    # ---- 손끝 최소 높이: robot.yaml 은 작업면 위 3 mm 까지 허용. 자가 측정은 빈 작업대에 더 가까이 갈 이유가 없음
    zmin_tbl = float(_g(cfg, "safety.z_above_table_min_mm", 3.0))
    notes.append(Note("safety.min_clear_mm", seed_b.min_clear_mm, max(seed_b.min_clear_mm, zmin_tbl),
                      f"그대로 15: robot.yaml z_above_table_min_mm {zmin_tbl:g} 보다 엄함 (닫힌 손가락이 가장 낮음)"))

    # ---- 작업 공간
    w, why = real_workspace(cfg)
    p.workspace = w
    for k, v in (("x_min", w.x_min), ("x_max", w.x_max), ("y_min", w.y_min), ("y_max", w.y_max)):
        ov[f"fixed.{k}"] = v
    notes.append(Note("fixed.workspace", "평면도 홈 사각형", f"X {w.x_min:g}~{w.x_max:g} · Y {w.y_min:g}~{w.y_max:g}", why))
    tz = _g(cfg, "table.z_mm")
    if tz is not None:
        cx, cy = WORKSPACE.center
        d = abs(float(tz) - w.table_z(cx, cy))
        notes.append(Note("table.z_mm", round(w.table_z(cx, cy), 2), float(tz),
                          f"robot.yaml 작업면 {tz} 와 평면 가운데 높이 차 {d:.1f} mm "
                          + ("→ 일치" if d < 1.5 else "→ 다름, 확인 필요")))

    # ---- 손목 카메라 (RealSense D435i, Hand-Eye) → ℓ_cam 사전값 · 범위
    t = _g(cfg, "vision.T_gripper2camera")
    zc = float(_g(cfg, "vision.z_correction_mm", 0.0) or 0.0)
    if t:
        l_cam = abs(float(t[2][3]))
        lo, hi = max(20.0, l_cam - 2 * max(abs(zc), 15.0)), l_cam + 2 * max(abs(zc), 15.0)
        lr = (round(min(seed_b.l_cam_range[0], lo), 1), round(max(seed_b.l_cam_range[1], hi), 1))
        p.bounds = replace(p.bounds, l_cam_range=lr)
        notes.append(Note("calib.l_cam_range", str(seed_b.l_cam_range), str(lr),
                          f"Hand-Eye 로 카메라가 손끝 뒤 {l_cam:.0f} mm, 임시 깊이 보정 {zc:+g} mm → 실제 ℓ_cam 이 "
                          f"{l_cam - abs(zc):.0f}~{l_cam + abs(zc):.0f} 일 수 있음. 제안 범위 상한 200 이면 정상 값도 실패로 봄"))
        low_cam = seed_b.min_clear_mm + l_cam
        notes.append(Note("calib.z_min", "측정", f"≤ {low_cam:.0f} 로만 나올 수 있음",
                          f"카메라가 손끝 뒤 {l_cam:.0f} mm 라 가장 낮은 자세에서도 작업대까지 약 {low_cam:.0f} mm. "
                          "D435 최소 거리(해상도에 따라 약 105~280 mm)가 그보다 짧으면 경계를 못 봄 → 이 값을 z_min 으로 씀 "
                          "(d_c 가 커지는 쪽 = 안전)"))
        if zc:
            warn.append(f"robot.yaml vision.z_correction_mm {zc:+g} (임시 깊이 보정) → 예측 깊이와 실제 깊이가 그만큼 어긋나면 "
                        "모든 화소가 '바뀜' 으로 보여 폐루프 판정이 오경보. Hand-Eye 를 다시 하거나 자가 측정 ℓ_cam 으로 맞춘 뒤에 켤 것")
    # ---- 고정 카메라: real launch 는 RealSense(손목)만 띄움
    p.fixed_camera = False
    p.unavailable_nodes = frozenset({"fixed_watch"})
    notes.append(Note("fixed_camera", "C270 있음", "없음",
                      "camera:=on 은 RealSense rs_launch 만 띄움 (손목). 고정 카메라 · 마지막 몇 cm 위 감시는 실물에 없음 "
                      "→ 자가 측정의 고정 카메라 단계 건너뜀, 흐름도 '위 고정 카메라로 감시' 흐리게"))
    warn.append("고정 카메라가 없어 마지막 구간(d_c 안)은 아무도 보지 않음 → 그 구간에서 밀리면 쥔 뒤 비교(4.7)로만 알 수 있음")

    # ---- 판정 숫자: 센서 잡음을 재기 전이라 근거가 없음 → 제안값 그대로
    fps = 30.0
    notes.append(Note("tune.*", "제안값", "제안값",
                      f"κ · ε · A_min · η · T_hold 는 실물 잡음(σ) 을 잰 뒤에야 근거가 생김. f 15 Hz 는 RealSense {fps:g} fps 의 반 이하라 그대로"))

    # ---- 그 밖에 실물 설정에서 본 것
    if str(_g(cfg, "gripper.grip_check_mode", "")) == "warn":
        warn.append("robot.yaml gripper.grip_check_mode: warn (폭 읽기 미확인) → '집었나?' 를 그리퍼 폭으로 판정 못 함, 손목 영상으로만")
    if _g(cfg, "place_force.enabled") is False:
        warn.append("robot.yaml place_force.enabled: false (주석은 '실제 로봇에서 true') → 놓을 때 닿음 감지 없이 위치로만 내려감")
    mp = str(args.get("model_path") or "")
    yaml_mp = str(_g(cfg, "camera_scan.model_path", "") or "")
    if mp:
        ok = os.path.isfile(os.path.expanduser(mp))
        notes.append(Note("model_path", yaml_mp or "-", mp, "인지 노드에 들어감" + ("" if ok else " — 파일 없음!")))
        if not ok:
            warn.append(f"model_path {mp} 파일이 없음 → 인지 실패")
    elif yaml_mp and not os.path.isfile(os.path.expanduser(yaml_mp)):
        warn.append(f"model_path 인자가 없고 robot.yaml {yaml_mp} 도 없음 → 인지 실패")
    p.plan = replace(seed_p, stop_speeds=stops)
    p.bounds = replace(p.bounds, speed_cap=cap, workspace=w)
    return p
