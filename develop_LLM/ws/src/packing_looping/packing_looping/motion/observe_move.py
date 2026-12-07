"""관찰 자세 이동 (12-01, 방안 3: 관찰은 정확히 멈춰서, 이동 중에는 보이면 갱신).

왜 따로 있나
  주문 전 관찰을 speedl look 스킬로 하면 위치(x, y, z)만 맞고 손목(A − C)은 안 돈다. 실행기는 그리퍼 기준이라
  yaw 를 180° 로 접는데 (그리퍼는 앞뒤 대칭), 카메라는 TCP 에서 약 83 mm 떨어져 달려 있어 180° 차이 = 다른 시야다.
  그래서 관찰 자세는 위치 · 방향 전체(posx 6개)를 두산 movejx 로 보낸다. 손목 회전을 접지 않는다.

카메라 시야 → TCP 자세 (tcp_for_camera_view)
  T_base_cam = T_base_tcp · T_tcp_cam. 손끝이 아래를 보는 TCP(A, 180, C) 를 원점에 두고 카메라 광축이 작업대 면과
  만나는 점 h0 를 구한 뒤, TCP 를 (보고 싶은 점 − h0) 만큼 옮긴다 (평행 이동은 광축 교점도 같이 옮김).

움직이기 전 검사 (plan_observe_move, 하나라도 안 되면 움직이지 않고 이유를 돌려줌)
  1. 목표 형식 (숫자 6개) · 작업 공간 상자 · 도달 반경 · 천장 (손끝 높이)
  2. 현재 해 공간 sol 로 ikin → fkin 되돌림이 목표와 같음 (두산 ikin 은 성공 여부를 따로 안 줌)
  3. 관절 한계 (m0609 urdf: J3 ±150°, 나머지 ±360°) · 관절마다 한 번에 도는 양 (J6 감김 방지)
  4. 경로: movejx 는 관절 보간이라 직선이 아니다. 현재 → 목표 관절을 n 등분해 fkin 으로 손끝 위치를 보고
     작업대 위 여유 높이 · 작업 공간 안인지 본다. [추정] 두산 제어기의 관절 보간이 선형 관절 보간과 같다고 보고
     샘플 사이는 여유 높이로 덮는다 — 충돌 없음을 보장하지 않는다. 확인할 수 없으면 움직이지 않는다.

실행 (ObserveMover)
  지휘 스레드는 막지 않는다: 검사 · movejx(동기) 는 별도 스레드, 결과는 post 로 지휘 스레드에 돌아온다.
  제어권: guard.acquire('movejx') 가 speedl 0 을 보내고 speedl 을 막음 → 잠깐 기다린 뒤 movejx → 끝 · 실패 ·
  취소 · 예외 모두 finally 에서 guard.release. 취소 · 안전 정지면 move_stop(DR_QSTOP) 을 따로 부른다.
"""
from __future__ import annotations

import math
import threading
import time
from dataclasses import dataclass, field
from typing import Callable, Optional, Protocol

import numpy as np

from ..hw.transforms import posx_to_matrix


class Kin(Protocol):
    def current_posj(self) -> Optional[list]: ...
    def solution_space(self) -> Optional[int]: ...
    def ikin(self, posx, sol: int) -> Optional[list]: ...
    def fkin(self, posj) -> Optional[list]: ...
    def movejx(self, posx, vel: float, acc: float, sol: int) -> bool: ...
    def movej(self, posj, vel: float, acc: float) -> bool: ...
    def stop(self) -> None: ...


@dataclass
class ObserveMoveConfig:
    """전부 코드 기본값 [미정: 실측 · 팀 확정 전]. 관절 한계만 m0609 urdf 에서 읽은 값."""
    vel_deg_s: float = 20.0                      # movejx 관절 속도 (느리게)
    acc_deg_s2: float = 40.0
    joint_limits_deg: tuple = ((-360, 360), (-360, 360), (-150, 150), (-360, 360), (-360, 360), (-360, 360))
    max_joint_turn_deg: float = 200.0            # 관절 하나가 한 번에 이보다 많이 돌면 거부 (J6 케이블 감김 · 큰 휘두름)
    clear_mm: float = 60.0                       # 경로 샘플 손끝 높이 ≥ 작업대 + 이 값
    n_samples: int = 16
    pose_tol_mm: float = 1.0                     # ikin → fkin 되돌림 허용
    pose_tol_deg: float = 1.0
    handoff_wait_s: float = 0.15                 # speedl 0 뒤 movejx 까지 기다림 [미정: 두산 스트림 끝나는 조건 미확인]
    near_mm: float = 3.0                         # 이미 이만큼 가까우면 (방향도) 움직이지 않음
    near_deg: float = 2.0
    arrive_mm: float = 15.0                      # 이동 뒤 '새로 읽은' 자세가 목표와 이만큼 안이어야 도착 [튜닝]
    arrive_deg: float = 5.0
    fresh_pose_s: float = 3.0                    # 이동 뒤 새 자세를 이만큼 기다림 (12-02 실물: movejx 동안 자세 9 s 끊김)

    @classmethod
    def from_config(cls, cfg: dict) -> "ObserveMoveConfig":
        o = (cfg.get("camera_scan") or {}).get("observe_move") or {}
        return cls(**{k: (tuple(map(tuple, v)) if k == "joint_limits_deg" else v) for k, v in o.items()
                      if k in cls.__dataclass_fields__})


@dataclass
class ObservePlan:
    ok: bool
    why: str = ""
    target: list = field(default_factory=list)
    sol: Optional[int] = None
    q0: Optional[list] = None
    q1: Optional[list] = None
    path_min_tip_z: Optional[float] = None
    skip: bool = False                           # 이미 그 자세
    joint: bool = False                          # J6 를 ±360° 바꾼 같은 자세 → movej(q1) 로 감 (movejx 는 관절을 못 고름)


# ---------------------------------------------------------------- 계산
def camera_view_point(tcp_posx, tcp_to_camera, plane_z: float):
    """TCP 자세에서 카메라 광축(+z)이 높이 plane_z 면과 만나는 점 (x, y). 위를 보면 None."""
    T = posx_to_matrix(tcp_posx) @ np.asarray(tcp_to_camera, float)
    o, d = T[:3, 3], T[:3, 2]
    if d[2] >= -1e-6:
        return None
    s = (plane_z - o[2]) / d[2]
    return float(o[0] + s * d[0]), float(o[1] + s * d[1])


def tcp_for_camera_view(view_xy, tcp_z: float, wrist_deg: float, tcp_to_camera, plane_z: float) -> list:
    """카메라 광축이 (view_xy, plane_z) 를 지나도록 하는, 손끝이 아래를 보는 TCP 자세 [x, y, z, A, 180, C].
    A − C = wrist_deg 이고 A = wrist, C = 0 으로 둔다 (회전은 접지 않음: 카메라는 앞뒤가 다르다)."""
    base = [0.0, 0.0, float(tcp_z), float(wrist_deg), 180.0, 0.0]
    h = camera_view_point(base, tcp_to_camera, plane_z)
    if h is None:
        raise ValueError("이 자세에서는 카메라가 작업대를 보지 않음")
    return [float(view_xy[0]) - h[0], float(view_xy[1]) - h[1], float(tcp_z), float(wrist_deg), 180.0, 0.0]


def inside_with_margin(p, workspace: Callable[[list], str], margin_mm: float = 20.0) -> bool:
    """작업 공간 안이고, x · y 로 ±margin_mm 밀어도 안 (다음 시점으로 가는 경로가 한계를 넘지 않게)."""
    if workspace(p):
        return False
    m = margin_mm
    return all(not workspace([p[0] + a, p[1] + b] + list(p[2:])) for a, b in ((m, 0.0), (-m, 0.0), (0.0, m), (0.0, -m)))


def slide_inward(target, workspace: Callable[[list], str], max_mm: float, step_mm: float = 10.0,
                 margin_mm: float = 20.0):
    """작업 공간 밖 관찰 목표를 같은 높이 · 같은 방향 그대로 로봇 쪽(베이스 축 방향)으로 step_mm 씩 당긴다 (상자 훑기, 12-03).
    가장 먼저 '여유 안' (x · y 로 ±margin_mm 밀어도 안) 인 자리를 돌려준다 — 한계 바로 안이면 다음 시점으로 가는
    경로가 한계를 넘음 (12-03 실물 y 329). max_mm 안에 여유 자리가 없으면 처음 들어온 자리, 그것도 없으면 None.
    처음부터 안이면 그대로 (여유 검사 안 함: 원래 가던 시점은 바꾸지 않는다)."""
    t = [float(v) for v in list(target)[:6]]
    if not workspace(t):
        return t
    r = math.hypot(t[0], t[1])
    if r < 1e-6:
        return None
    ux, uy = t[0] / r, t[1] / r
    nudges = [(margin_mm, 0.0), (-margin_mm, 0.0), (0.0, margin_mm), (0.0, -margin_mm)] if margin_mm > 0 else []
    first = None
    d = step_mm
    while d <= max_mm + 1e-9:
        p = [t[0] - ux * d, t[1] - uy * d] + t[2:]
        if not workspace(p):
            if not nudges or inside_with_margin(p, workspace, margin_mm):
                return p
            first = first or p
        d += step_mm
    return first


def pose_error(a, b) -> tuple[float, float]:
    """(위치 mm, 회전 deg). 회전은 회전 행렬 사이 각 — 오일러 각을 직접 빼지 않고, 180° 를 같게 보지 않는다."""
    A, B = posx_to_matrix(a), posx_to_matrix(b)
    dp = float(np.linalg.norm(A[:3, 3] - B[:3, 3]))
    c = (float(np.trace(A[:3, :3].T @ B[:3, :3])) - 1.0) / 2.0
    return dp, math.degrees(math.acos(max(-1.0, min(1.0, c))))


def _finite6(v) -> bool:
    try:
        return v is not None and len(v) >= 6 and all(math.isfinite(float(x)) for x in list(v)[:6])
    except (TypeError, ValueError):
        return False


def plan_observe_move(target, kin: Kin, cur_posx, table_z: float, cfg: ObserveMoveConfig,
                      workspace: Optional[Callable[[list], str]] = None,
                      tip_z_of: Callable[[list], float] = lambda p: float(p[2])) -> ObservePlan:
    """움직이기 전 검사 (로봇은 안 움직임: ikin · fkin · 현재 관절 읽기만). 첫 실패에서 이유와 함께 ok=False.
    workspace(posx) → 문제 설명 (없으면 ""). tip_z_of(posx) → 손끝 높이 (TCP 와 손끝이 다를 때)."""
    if not _finite6(target):
        return ObservePlan(False, f"관찰 목표 형식이 posx 6개가 아님: {target!r}")
    target = [float(v) for v in list(target)[:6]]
    if cur_posx is not None:
        dp, da = pose_error(cur_posx, target)
        if dp <= cfg.near_mm and da <= cfg.near_deg:
            return ObservePlan(True, "이미 관찰 자세", target, skip=True)
    if workspace is not None:
        w = workspace(target)
        if w:
            return ObservePlan(False, f"관찰 목표가 작업 공간 밖: {w}", target)
    if tip_z_of(target) < table_z + cfg.clear_mm:
        return ObservePlan(False, f"관찰 목표 손끝 높이 {tip_z_of(target):.0f} < 작업대 + {cfg.clear_mm:.0f}", target)
    sol = kin.solution_space()
    if sol is None:
        return ObservePlan(False, "현재 해 공간을 못 읽음", target)
    q0 = kin.current_posj()
    if not _finite6(q0):
        return ObservePlan(False, "현재 관절각을 못 읽음", target, sol)
    q1 = kin.ikin(target, sol)
    if not _finite6(q1):
        return ObservePlan(False, f"역기구학 실패 (해 공간 {sol})", target, sol, q0)
    back = kin.fkin(q1)
    if not _finite6(back):
        return ObservePlan(False, "순기구학 확인 실패", target, sol, q0, q1)
    dp, da = pose_error(target, back)
    if dp > cfg.pose_tol_mm or da > cfg.pose_tol_deg:
        return ObservePlan(False, f"해 공간 {sol} 로 갈 수 없는 자세 (되돌림 오차 {dp:.1f} mm · {da:.1f}°)",
                           target, sol, q0, q1)
    for i, (q, (lo, hi)) in enumerate(zip(q1, cfg.joint_limits_deg), 1):
        if not lo <= q <= hi:
            return ObservePlan(False, f"J{i} {q:.0f}° 가 한계 {lo}~{hi}° 밖", target, sol, q0, q1)
    joint = False
    if abs(q1[5] - q0[5]) > cfg.max_joint_turn_deg:       # J6 ±360° 는 같은 자세: 덜 도는 쪽이 한계 안이면 그 관절값으로
        lo6, hi6 = cfg.joint_limits_deg[5]                # (12-02 실물: 상자 · 재확인 시점이 J6 258~264° 로 거부)
        alts = [q1[5] + d for d in (-360.0, 360.0) if lo6 <= q1[5] + d <= hi6]
        best = min(alts, key=lambda v: abs(v - q0[5]), default=None)
        if best is not None and abs(best - q0[5]) <= cfg.max_joint_turn_deg:
            q1 = list(q1[:5]) + [best] + list(q1[6:])
            joint = True
    for i, (a, b) in enumerate(zip(q0, q1), 1):
        if abs(b - a) > cfg.max_joint_turn_deg:
            return ObservePlan(False, f"J{i} 가 한 번에 {abs(b - a):.0f}° 돌아야 함 (> {cfg.max_joint_turn_deg:.0f}°)",
                               target, sol, q0, q1)
    zmin = math.inf
    for k in range(cfg.n_samples + 1):                    # 경로 샘플 (시작 포함: 낮은 곳에서 출발하면 거부)
        u = k / cfg.n_samples
        q = [a + (b - a) * u for a, b in zip(q0, q1)]
        p = kin.fkin(q)
        if not _finite6(p):
            return ObservePlan(False, f"경로 확인 실패 ({u:.2f} 지점 순기구학)", target, sol, q0, q1)
        z = tip_z_of(p)
        zmin = min(zmin, z)
        if z < table_z + cfg.clear_mm:
            return ObservePlan(False, f"경로 {u:.0%} 지점 손끝 높이 {z:.0f} mm < 작업대 + {cfg.clear_mm:.0f} "
                                      f"(먼저 위로 올린 뒤 다시)", target, sol, q0, q1, zmin)
        if workspace is not None and 0 < k < cfg.n_samples:
            w = workspace(p)
            if w:
                return ObservePlan(False, f"경로 {u:.0%} 지점이 작업 공간 밖: {w}", target, sol, q0, q1, zmin)
    return ObservePlan(True, "J6 반대로 돌기 (movej)" if joint else "", target, sol, q0, q1, zmin, joint=joint)


# ---------------------------------------------------------------- 실행
class ObserveMover:
    """관찰 자세로 movejx. start() 는 지휘 스레드에서 부르고 바로 돌아온다. 결과는 post(done(ok, why)) 로.
    armed=False 면 검사만 하고 움직이지 않는다 (done(True, '검사만 …'))."""

    def __init__(self, kin: Kin, guard, post: Callable[[Callable[[], None]], None], cfg: ObserveMoveConfig,
                 table_z: float, cur_posx: Callable[[], Optional[list]], armed: bool,
                 workspace: Optional[Callable[[list], str]] = None,
                 tip_z_of: Callable[[list], float] = lambda p: float(p[2]), log: Callable[[str], None] = print,
                 sleep: Callable[[float], None] = time.sleep, pose_t: Optional[Callable[[], Optional[float]]] = None,
                 now: Callable[[], float] = time.monotonic):
        self.kin, self.guard, self.post, self.cfg = kin, guard, post, cfg
        self.table_z, self.cur_posx, self.armed = table_z, cur_posx, armed
        self.workspace, self.tip_z_of, self.log, self.sleep = workspace, tip_z_of, log, sleep
        self.pose_t, self.now = pose_t, now        # pose_t: 마지막 자세 읽은 시각 (now 와 같은 시계). None 이면 기다리지 않음
        self.state = "idle"                       # idle · checking · moving
        self.last_plan: Optional[ObservePlan] = None
        self._cancel = threading.Event()
        self._lock = threading.Lock()
        self._t: Optional[threading.Thread] = None

    @property
    def busy(self) -> bool:
        return self.state != "idle"

    def start(self, target, done: Callable[[bool, str], None]) -> bool:
        with self._lock:
            if self.state != "idle":
                return False
            self.state = "checking"
            self._cancel.clear()
        self._t = threading.Thread(target=self._run, args=(list(target), done), name="packing_looping-observe",
                                   daemon=True)
        self._t.start()
        return True

    def start_joint(self, posj, done: Callable[[bool, str], None]) -> bool:
        """관절 목표 movej (화면 '홈으로'). 같은 스레드 · 제어권 · 취소 경로. 검사는 관절 한계만
        (경로 높이 검사가 없으므로 부르는 쪽이 손끝을 먼저 올린다: SkillMotion.go_joint)."""
        with self._lock:
            if self.state != "idle":
                return False
            self.state = "checking"
            self._cancel.clear()
        self._t = threading.Thread(target=self._run_joint, args=(list(posj), done), name="packing_looping-joint",
                                   daemon=True)
        self._t.start()
        return True

    def _run_joint(self, posj, done) -> None:
        for i, (q, (lo, hi)) in enumerate(zip(posj, self.cfg.joint_limits_deg), 1):
            if not lo <= q <= hi:
                return self._finish(done, False, f"J{i} {q:.0f}° 가 한계 {lo}~{hi}° 밖")
        if not self.armed:
            return self._finish(done, True, "검사만 함 (armed 아님)")
        if not self.guard.acquire("movejx"):
            return self._finish(done, False, "speedl 제어권을 못 넘겨받음 (안전 정지 중이거나 다른 이동 중)")
        ok, why = False, ""
        try:
            self.sleep(self.cfg.handoff_wait_s)
            if self._cancel.is_set():
                why = "취소됨"
            else:
                with self._lock:
                    self.state = "moving"
                ok = bool(self.kin.movej(posj, self.cfg.vel_deg_s, self.cfg.acc_deg_s2))
                why = "취소됨 (정지 요청)" if self._cancel.is_set() else ("도착" if ok else "movej 실패")
                ok = ok and not self._cancel.is_set()
        except Exception as e:
            ok, why = False, f"movej 오류: {e!r}"
        finally:
            self.guard.release("movejx")
        self._finish(done, ok, why)

    def cancel(self, why: str = "") -> None:
        """취소 · 일시정지 · 안전 정지. movejx 중이면 move_stop 을 바로 부른다 (speedl 0 으로는 movejx 가 안 멈춤)."""
        self._cancel.set()
        if self.state == "moving":
            try:
                self.kin.stop()
                self.log(f"관찰 이동 정지 요청 (move_stop): {why}")
            except Exception as e:                # 정지 실패는 크게 알림: 실제 비상정지 장치를 쓰라고
                self.log(f"관찰 이동 정지 실패 → 비상정지 장치를 쓰세요: {e!r}")

    def _arrived(self, target) -> tuple[bool, str]:
        """이동이 끝난 '뒤' 읽은 자세로만 도착 판정 (12-02 실물: 9 s 묵은 자세로 '도착 (오차 239.5 mm)' 을 냄)."""
        t_end = self.now()
        if self.pose_t is not None:
            while True:
                t = self.pose_t()
                if t is not None and t > t_end:
                    break
                if self.now() - t_end > self.cfg.fresh_pose_s or self._cancel.is_set():
                    return False, f"이동 뒤 로봇 자세를 {self.cfg.fresh_pose_s:.1f} s 동안 못 읽음 — 도착 확인 불가"
                self.sleep(0.05)
        cur = self.cur_posx()
        if cur is None:
            return False, "이동 뒤 로봇 자세 없음 — 도착 확인 불가"
        dp, da = pose_error(cur, target)
        if dp > self.cfg.arrive_mm or da > self.cfg.arrive_deg:
            return False, f"도착 확인 실패 (목표와 {dp:.1f} mm · {da:.1f}°)"
        return True, f"도착 (오차 {dp:.1f} mm · {da:.1f}°)"

    def _finish(self, done, ok: bool, why: str) -> None:
        with self._lock:
            self.state = "idle"
        self.post(lambda: done(ok, why))

    def _run(self, target, done) -> None:
        try:
            plan = plan_observe_move(target, self.kin, self.cur_posx(), self.table_z, self.cfg, self.workspace,
                                     self.tip_z_of)
        except Exception as e:
            return self._finish(done, False, f"관찰 이동 검사 오류: {e!r}")
        self.last_plan = plan
        if not plan.ok:
            return self._finish(done, False, plan.why)
        if plan.skip:
            return self._finish(done, True, plan.why)
        if self._cancel.is_set():
            return self._finish(done, False, "취소됨")
        if not self.armed:
            return self._finish(done, True, f"검사만 함 (armed 아님): 경로 최저 손끝 {plan.path_min_tip_z:.0f} mm")
        if not self.guard.acquire("movejx"):
            return self._finish(done, False, "speedl 제어권을 못 넘겨받음 (안전 정지 중이거나 다른 이동 중)")
        ok, why = False, ""
        try:
            self.sleep(self.cfg.handoff_wait_s)
            if self._cancel.is_set():
                why = "취소됨"
            else:
                with self._lock:
                    self.state = "moving"
                if plan.joint:
                    ok = bool(self.kin.movej(plan.q1, self.cfg.vel_deg_s, self.cfg.acc_deg_s2))
                else:
                    ok = bool(self.kin.movejx(plan.target, self.cfg.vel_deg_s, self.cfg.acc_deg_s2, plan.sol))
                if self._cancel.is_set():
                    ok, why = False, "취소됨 (정지 요청)"
                elif not ok:
                    why = "movej 실패" if plan.joint else "movejx 실패"
                else:
                    ok, why = self._arrived(plan.target)
                    if ok and plan.joint:
                        why += " · J6 반대로 돌기"
        except Exception as e:
            ok, why = False, f"movejx 오류: {e!r}"
        finally:
            self.guard.release("movejx")
        self._finish(done, ok, why)
