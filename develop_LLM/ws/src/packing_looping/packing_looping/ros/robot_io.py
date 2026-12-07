"""로봇 입출력 (ROS 없이 시험 가능한 부분, 설계 4장 RosWorld · motion_node).

SpeedlGuard  speedl 명령을 실물로 보내기 전 마지막 문지기
  - 속도 상한 (직선 크기 · 회전), 작업 공간 상자 · 바닥: 바깥으로 가는 성분만 0 (안으로는 됨)
  - 감시 watchdog_s: 새 명령이 끊기면 0 을 한 번 보낸다 (컨트롤러 speedl time 도 같은 값이라 이중 안전)
  - armed=False (dry_run): 아무것도 보내지 않는다. stop(): 0 을 보내고 resume() 까지 막는다
  - 팔 수평 도달 거리 reach_min ~ reach_max 밖으로 가는 반지름 성분도 0 (robot.yaml safety, 12-01 추가)
PoseBuffer   시각이 붙은 TCP posx 기록 → 찍은 순간 자세 (선형 보간, 짧은 외삽만)
RosRobot     pack_core.motion.skills.Robot 약속 (tcp · yaw · speedl · gripper_open · gripper_close)
  실물 맞춤 (12-01, hw/grasp_geometry 와 같은 규칙):
  - yaw(): 스킬 실행기는 손목을 '물건 yaw(긴 변 방향)' 에 맞춘다. 실물 손가락은 손목 0° 에서 BASE X(finger_close_dir) 로
    닫히므로 그대로면 긴 변을 쥐러 간다 (오레오 220 mm > 최대 110). → yaw() = 손목 + close_dir − 90° 로 알려 주어
    실행기가 맞추면 손가락이 물건 yaw + 90° (짧은 변) 으로 닫힌다 (grasp_geometry.wrist_deg_for_item 과 같음).
  - tcp(): z 는 '실제 손끝' 높이 = TCP z − tip_offset(지금 벌린 폭). RG2 는 벌릴수록 손끝이 올라간다 (110 에서 39 mm).
    실행기는 손끝을 물건 윗면 − 깊이로 보내므로 벌린 폭에 따라 TCP 가 알맞게 더 내려간다 (robot.yaml pick_compensation open).
  - 그리퍼: 명령은 따로 스레드에서 (RG2 Modbus 는 1 ~ 9 s 막힘) → 제어 주기를 막지 않는다. 실행기는 gripper_busy ·
    grip_begin · grip_result 로 기다린다. 운반 중 잡힘 비트도 그 스레드가 0.2 s 마다 읽어 둔다 (grip_held 는 읽어 둔 값).
  - prepare_pick(물건 이름, 크기): 쥐는 폭 = 짧은 변 − squeeze, 힘 = robot.yaml items.<>.grip_force_n (없으면 기본),
    접근 벌림 = 짧은 변 + approach_open_margin (최대 벌림까지).

단위: posx = [x, y, z (mm), A, B, C (deg, ZYZ)], 그리퍼가 아래를 볼 때 yaw = A − C.
speedl 6 축 = [vx, vy, vz (mm/s), wx, wy, wz (deg/s)] · acc = [직선 mm/s², 회전 deg/s²] (DSR speedl 과 같음).
"""
from __future__ import annotations

import bisect
import math
import threading
import time
from dataclasses import dataclass
from typing import Callable, Optional, Sequence

import numpy as np


@dataclass
class GuardConfig:
    v_max: float = 250.0                  # mm/s 직선 속도 상한 (구간 설정보다 커야 함, 최후 안전)
    w_max_deg: float = 60.0               # deg/s 손목 회전 상한
    box: tuple = (100.0, 900.0, -500.0, 500.0, 40.0, 700.0)   # x0, x1, y0, y1, z_min, z_max (BASE mm, TCP 기준)
    watchdog_s: float = 0.1
    acc: tuple = (400.0, 120.0)
    reach: tuple = (0.0, 1e9)             # 베이스 축에서 TCP 수평 거리 (min, max) mm
    ceiling: Optional[Callable[[float], float]] = None   # 수평 거리 → TCP 최대 z (팔 높이 한도). 넘으면 위 · 바깥 성분 0


def guard_config_from(cfg: dict, table_z: float) -> GuardConfig:
    """robot.yaml safety → GuardConfig. z 위는 700 (팔 높이 한도는 실행기 경로가 넘지 않음) [코드 기본값]."""
    s = cfg.get("safety", {})
    x0, x1 = (float(v) for v in s.get("x_mm", (250.0, 720.0)))
    y0, y1 = (float(v) for v in s.get("y_mm", (-330.0, 330.0)))
    zmin = table_z + float(s.get("z_above_table_min_mm", 3.0))
    ceiling = None
    if "robot" in cfg and "arm" in cfg.get("robot", {}):
        from ..hw.reach import ArmModel, max_tcp_z_mm
        arm = ArmModel.from_config(cfg)
        ceiling = lambda r: max_tcp_z_mm(r, arm) + 0.5 * arm.margin_mm   # noqa: E731  실행기 한도보다 조금 위 (마지막 방어)
    return GuardConfig(box=(x0, x1, y0, y1, zmin, 700.0),
                       reach=(float(s.get("reach_min_mm", 200.0)), float(s.get("reach_max_mm", 730.0))),
                       ceiling=ceiling)


def _wrap(deg: float) -> float:
    return (deg + 180.0) % 360.0 - 180.0


class SpeedlGuard:
    def __init__(self, cfg: GuardConfig, send: Callable[[list, list, float], None],
                 now: Callable[[], float] = time.monotonic, armed: bool = False):
        self.cfg, self.send, self.now, self.armed = cfg, send, now, armed
        self.last = [0.0] * 6
        self.t_cmd = -1e9
        self.stale = True
        self.stopped = False
        self.n_sent = 0
        self.owner = "speedl"          # 지금 팔에 명령하는 쪽. speedl 이 아니면 (movejx 관찰 이동) speedl 을 하나도 안 보냄
        self.blocked = 0               # 제어권이 없어 막은 speedl 수 (시험 · 진단)
        self.last_in = [0.0] * 6       # [진단] 실행기가 요청한 속도 (자르기 전)
        self.n_ceil = 0                # [진단] 팔 높이 상한에서 위 · 바깥 성분을 0 으로 만든 횟수
        self.n_box = 0                 # [진단] 작업 공간 상자 경계에서 성분을 0 으로 만든 횟수
        self._lock = threading.Lock()

    # ---------------------------------------------------------------- 제어권 (speedl ↔ movejx)
    def acquire(self, owner: str) -> bool:
        """speedl 을 0 으로 끊고 제어권을 owner 에 넘김. 이미 다른 쪽이 갖고 있거나 안전 정지 중이면 False."""
        with self._lock:
            if self.owner != "speedl" or self.stopped:
                return False
            self.last, self.stale = [0.0] * 6, True
            self._send(self.last, self.cfg.watchdog_s)   # 마지막 speedl 이 남지 않게 0 을 명시적으로
            self.owner = owner
            return True

    def release(self, owner: str) -> None:
        """제어권을 speedl 로 되돌림. 다음 speedl 은 0 에서 다시 시작 (실행기가 속도를 0 부터 올림)."""
        with self._lock:
            if self.owner == owner:
                self.owner = "speedl"
                self.last, self.t_cmd, self.stale = [0.0] * 6, self.now(), True

    def clip(self, v6: list, tcp, tip_z: Optional[float] = None) -> list:
        """tip_z: 실제 손끝 높이 (그리퍼 폭 보정). 있으면 바닥(z_min)은 손끝으로 본다 — robot.yaml
        z_above_table_min_mm 는 '손끝이 작업면보다 위'. (12-02 실물: TCP 로 보면 폭 61 mm 일 때 손끝이 7.8 mm 더 높아
        10 mm 짜리 마이쮸를 잡을 만큼 못 내려가고 COMMIT 에서 멈춤)"""
        c = self.cfg
        v = [float(x) for x in v6]
        n = math.hypot(math.hypot(v[0], v[1]), v[2])
        if n > c.v_max:
            v[:3] = [x * c.v_max / n for x in v[:3]]
        v[5] = max(-c.w_max_deg, min(c.w_max_deg, v[5]))
        v[3] = v[4] = 0.0                      # 그리퍼는 늘 아래를 본다 (기울이지 않음)
        if tcp is not None:
            x0, x1, y0, y1, z0, z1 = c.box
            for i, lo, hi in ((0, x0, x1), (1, y0, y1), (2, z0, z1)):
                p = float(tcp[i])
                p_lo = float(tip_z) if (i == 2 and tip_z is not None) else p
                if (p_lo <= lo and v[i] < 0) or (p >= hi and v[i] > 0):
                    v[i] = 0.0
                    self.n_box += 1
            r = math.hypot(float(tcp[0]), float(tcp[1]))
            if c.ceiling is not None and r > 1e-6 and float(tcp[2]) >= c.ceiling(r):
                vr = (v[0] * tcp[0] + v[1] * tcp[1]) / r
                if v[2] > 0 or vr > 0:
                    self.n_ceil += 1
                if v[2] > 0:
                    v[2] = 0.0
                if vr > 0:
                    v[0] -= vr * tcp[0] / r
                    v[1] -= vr * tcp[1] / r
            if r > 1e-6:
                ux, uy = float(tcp[0]) / r, float(tcp[1]) / r
                vr = v[0] * ux + v[1] * uy                       # 반지름 방향 성분
                if (r >= c.reach[1] and vr > 0) or (r <= c.reach[0] and vr < 0):
                    v[0] -= vr * ux
                    v[1] -= vr * uy
        return v

    def _send(self, v: list, t: float) -> None:
        if not self.armed:
            return
        self.send(v, list(self.cfg.acc), float(t))
        self.n_sent += 1

    def command(self, v4, t: float, tcp=None, tip_z: Optional[float] = None) -> list:
        """스킬 실행기의 (vx, vy, vz, wz[rad/s]) → 자르고 보냄. 보낸(보낼) 6 축을 돌려준다."""
        v6 = [float(v4[0]), float(v4[1]), float(v4[2]), 0.0, 0.0, math.degrees(float(v4[3]))]
        with self._lock:
            if self.owner != "speedl":                # movejx 가 움직이는 중: speedl 을 섞지 않음
                self.blocked += 1
                return [0.0] * 6
            self.last_in = v6
            v = [0.0] * 6 if self.stopped else self.clip(v6, tcp, tip_z)
            self.last, self.t_cmd, self.stale = v, self.now(), False
            self._send(v, t)
        return v

    def tick(self) -> None:
        """motion 스레드가 주기마다 부름: 명령이 watchdog_s 넘게 없으면 0 을 한 번 보낸다."""
        with self._lock:
            if self.owner == "speedl" and not self.stale and self.now() - self.t_cmd > self.cfg.watchdog_s:
                self.stale = True
                self.last = [0.0] * 6
                self._send(self.last, self.cfg.watchdog_s)

    def stop(self) -> None:
        """래치. movejx 중이면 speedl 0 대신 그쪽 정지(move_stop)를 관찰 이동이 부른다 (ObserveMover.cancel)."""
        with self._lock:
            self.stopped, self.stale, self.last = True, True, [0.0] * 6
            if self.owner == "speedl":
                self._send(self.last, self.cfg.watchdog_s)

    def resume(self) -> None:
        with self._lock:
            self.stopped = False


class PoseBuffer:
    """(시각, posx) 기록. 두산 get_current_posx 를 일정 주기로 읽어 넣는다 (FK 가 없어 posx 를 직접 씀)."""

    def __init__(self, keep_s: float = 3.0, max_extrap_s: float = 0.05):
        self.keep_s, self.max_extrap_s = keep_s, max_extrap_s
        self.t: list[float] = []
        self.p: list[list[float]] = []
        self._lock = threading.Lock()

    def add(self, t: float, posx: Sequence[float]) -> None:
        with self._lock:
            if self.t and float(t) <= self.t[-1]:          # 늦게 온 답 (시각 순서가 깨지면 보간이 틀림) → 버림
                return
            self.t.append(float(t))
            self.p.append([float(v) for v in posx[:6]])
            while self.t and self.t[-1] - self.t[0] > self.keep_s:
                self.t.pop(0)
                self.p.pop(0)

    def latest(self) -> Optional[list[float]]:
        with self._lock:
            return list(self.p[-1]) if self.p else None

    def latest_t(self) -> Optional[float]:
        with self._lock:
            return self.t[-1] if self.t else None

    def gap_at(self, t0: float, t1: float) -> Optional[float]:
        """[t0, t1] 를 덮는 자료 중 이웃 두 자세 사이 가장 큰 간격 (속도 차분을 믿어도 되나). 덮지 못하면 None."""
        with self._lock:
            if len(self.t) < 2 or t0 < self.t[0] - self.max_extrap_s or t1 > self.t[-1] + self.max_extrap_s:
                return None
            i0 = max(bisect.bisect_right(self.t, t0) - 1, 0)
            i1 = min(bisect.bisect_left(self.t, t1), len(self.t) - 1)
            if i1 <= i0:
                return 0.0
            return max(self.t[k + 1] - self.t[k] for k in range(i0, i1))

    def at(self, t: float) -> Optional[list[float]]:
        with self._lock:
            if not self.t:
                return None
            if len(self.t) == 1:
                return list(self.p[0]) if abs(t - self.t[0]) <= self.max_extrap_s else None
            if t < self.t[0] - self.max_extrap_s or t > self.t[-1] + self.max_extrap_s:
                return None
            i = min(max(bisect.bisect_left(self.t, t), 1), len(self.t) - 1)
            t0, t1, p0, p1 = self.t[i - 1], self.t[i], self.p[i - 1], self.p[i]
        u = (t - t0) / (t1 - t0) if t1 > t0 else 0.0
        out = [a + (b - a) * u for a, b in zip(p0[:3], p1[:3])]
        out += [_wrap(a + _wrap(b - a) * u) for a, b in zip(p0[3:], p1[3:])]
        return out


@dataclass
class GripSpec:
    """robot.yaml gripper · items → 실물 쥐기 값. from_config 로 만든다."""
    max_open_mm: float = 110.0
    approach_margin_mm: float = 30.0
    squeeze_mm: float = 2.0
    force_default_n: float = 10.0
    force_n: dict = None                 # 상품 이름(product_id): 힘
    squeeze_by: dict = None
    finger_close_dir_deg: float = 0.0    # 손목 0° 에서 손가락이 닫히는 BASE 각도
    tcp_length_mm: float = 206.0
    finger_closed_mm: float = 0.0        # 0 이면 손끝 보정 안 함
    link_r_mm: float = 55.0
    pivot_gap_mm: float = 4.6
    empty_tol_mm: float = 5.0            # 잡힘 비트가 없을 때: 폭이 목표 − 이 값보다 작으면 빈손으로 봄
    wide_tol_mm: float = 0.0             # >0 이면 닫힌 폭이 목표 + 이 값보다 넓을 때 잡힘 비트가 켜져도 빈손. 기본 끔:
                                         # 12-02 실물에서 제대로 잡아도 읽은 폭이 목표 + 11~13 (오레오 50→61, 다이제 68→81),
                                         # 못 잡은 마이쮸는 28→44 (+16) → 차이가 작아 폭만으로 가를 수 없음

    @classmethod
    def from_config(cls, cfg: dict) -> "GripSpec":
        g, items = cfg.get("gripper", {}), cfg.get("items", {}) or {}
        force = {it["product_id"]: float(it["grip_force_n"]) for it in items.values()
                 if "product_id" in it and "grip_force_n" in it}
        sq = {it["product_id"]: float(it["grip_squeeze_mm"]) for it in items.values()
              if "product_id" in it and "grip_squeeze_mm" in it}
        return cls(float(g.get("max_open_mm", 110.0)), float(g.get("approach_open_margin_mm", 30.0)),
                   float(g.get("grip_squeeze_mm", 2.0)), float(g.get("grip_force_default_n", 10.0)), force, sq,
                   float(g.get("finger_close_dir_at_wrist0_deg", 0.0)),
                   float(cfg.get("robot", {}).get("tcp_offset_mm", [0, 0, 206.0])[2]),
                   float(g.get("finger_length_closed_mm", 0.0)), float(g.get("finger_link_radius_mm", 55.0)),
                   float(g.get("finger_pivot_gap_mm", 4.6)),
                   wide_tol_mm=float(g.get("grip_wide_tol_mm", 0.0)))

    def tip_offset(self, width_mm: float) -> float:
        """TCP z − 실제 손끝 z (grasp_geometry.tip_offset_mm 와 같은 식)."""
        if self.finger_closed_mm <= 0.0:
            return 0.0
        r, g = self.link_r_mm, self.pivot_gap_mm
        w = min(max(width_mm, 0.0), self.max_open_mm)
        h = lambda x: math.sqrt(max(r * r - ((x - g) / 2.0) ** 2, 0.0))  # noqa: E731
        return self.finger_closed_mm + h(w) - h(0.0) - self.tcp_length_mm


class RosRobot:
    """skills.Robot 약속을 실물(에뮬레이터)로. 그리퍼는 robot_control.gripper 의 open · grip · grip_detected 를 쓴다.
    그리퍼 명령은 전부 따로 스레드 하나에서 차례로 (_gq). 제어 주기는 결과를 기다리지 않는다."""

    def __init__(self, poses: PoseBuffer, guard: SpeedlGuard, gripper, spec: GripSpec | None = None,
                 log: Callable[[str], None] = print, grip_poll_s: float = 0.2, arm=None,
                 drop_width_mm: float = 5.0):
        import queue
        self.drop_width_mm = drop_width_mm             # 운반 중 실제 폭이 잡은 폭에서 이만큼 넘게 바뀌면 놓침 [튜닝]
        self.diag_poll = {"n": 0, "max_s": 0.0, "last_s": 0.0, "det": None, "w": None}   # [진단] 운반 중 그리퍼 읽기
        self.poses, self.guard, self.gripper = poses, guard, gripper
        self.arm = arm                                 # hw.reach.ArmModel (팔 높이 한도), 없으면 제한 안 함
        self.spec = spec or GripSpec()
        self.log, self.grip_poll_s = log, grip_poll_s
        self.width = self.spec.max_open_mm          # 마지막으로 명령한 벌림 폭 (손끝 보정용)
        self.close_width_mm, self.force_n = 0.0, self.spec.force_default_n
        self.pick_open_mm: float | None = None      # prepare_pick 뒤 첫 열기 폭
        self.holding = False
        self._held_bit: Optional[bool] = None
        self._abandon = False                          # 닫는 도중 정지됨 → 끝난 닫기 결과를 버림 (cancel_grip)
        self._result = None
        self._busy = 0
        self._lock = threading.Lock()
        self._gq: queue.Queue = queue.Queue()
        self._closing = False
        threading.Thread(target=self._gripper_loop, name="packing_looping-gripper", daemon=True).start()

    # ---------------------------------------------------------------- 자세
    def posx(self) -> list[float]:
        p = self.poses.latest()
        if p is None:
            raise RuntimeError("TCP 자세를 아직 못 읽음 (두산 get_current_posx)")
        return p

    def tip_width(self) -> float:
        """손끝 높이 계산에 쓰는 폭. 집으러 가는 동안(빈손 · prepare_pick 뒤)은 '닫을 폭' — RG2 는 닫히며 손끝이 내려가므로
        (폭 61 → 29 에서 6 mm) 목표 높이 · 바닥 한계를 닫힌 손끝으로 본다. (12-02 실물: 벌린 폭 기준으로 내려가 닫다가
        작업대에 막혀 44 mm 에서 멈춤 → 잡힘 비트 켜짐 → 잡음으로 오판)"""
        if not self.holding and self.pick_open_mm is not None and self.close_width_mm > 0.0:
            return self.close_width_mm
        return self.width

    def tcp(self) -> np.ndarray:
        """손끝 (x, y, z). z = TCP z − tip_offset(tip_width())."""
        p = self.posx()
        return np.array([p[0], p[1], p[2] - self.spec.tip_offset(self.tip_width())], float)

    def tip_ceiling(self, x: float, y: float) -> float:
        """(x, y) 에서 쓸 수 있는 손끝 최대 높이 = 팔 높이 한도(TCP) − 손끝 보정. 팔 모델이 없으면 제한 없음."""
        if self.arm is None:
            return float("inf")
        from ..hw.reach import horizontal_distance_mm, max_tcp_z_mm
        return max_tcp_z_mm(horizontal_distance_mm(x, y), self.arm) - self.spec.tip_offset(self.tip_width())

    def tcp_z_for_tip(self, tip_z: float) -> float:
        return tip_z + self.spec.tip_offset(self.tip_width())

    def tip_z_for_tcp(self, tcp_z: float) -> float:
        return tcp_z - self.spec.tip_offset(self.tip_width())

    def yaw(self) -> float:
        """실행기용 손목 각: 손가락 닫힘 방향 − 90° (실행기가 물건 yaw 에 맞추면 짧은 변을 쥠)."""
        p = self.posx()
        return math.radians(_wrap(p[3] - p[5] + self.spec.finger_close_dir_deg - 90.0))

    def speedl(self, v, t: float) -> None:
        p = self.poses.latest()
        self.guard.command(list(np.asarray(v, float)), t, tcp=p[:3] if p else None,
                           tip_z=self.tip_z_for_tcp(float(p[2])) if p else None)

    # ---------------------------------------------------------------- 그리퍼 (따로 스레드)
    def prepare_pick(self, product: str, dims) -> None:
        """다음 집기: 짧은 변을 쥔다 (yaw() 규칙과 짝)."""
        s = self.spec
        short = float(min(dims[0], dims[1]))
        sq = (s.squeeze_by or {}).get(product, s.squeeze_mm)
        self.close_width_mm = max(short - sq, 0.0)
        self.force_n = (s.force_n or {}).get(product, s.force_default_n)
        self.pick_open_mm = min(short + s.approach_margin_mm, s.max_open_mm)

    def _submit(self, job) -> None:
        with self._lock:
            self._busy += 1
        self._gq.put(job)

    def gripper_busy(self) -> bool:
        with self._lock:
            return self._busy > 0

    def gripper_open(self, width_mm: float) -> None:
        w = float(width_mm)
        if self.pick_open_mm is not None and not self.holding:   # 집으러 갈 때: 짧은 변 + 여유 (손끝이 덜 올라감)
            w = self.pick_open_mm
        w = min(w, self.spec.max_open_mm)
        self.width = w                                   # 손끝 보정은 명령한 폭 기준 (열리는 동안 실행기는 기다림)
        self.holding = False
        self._held_bit = None

        def job():
            self.gripper.open(w)
        self._submit(job)

    def grip_begin(self) -> None:
        self._result = None
        self._abandon = False
        target, force = self.close_width_mm, self.force_n

        def job():
            width = self.gripper.grip(target, force)
            det = self._detect()
            ok = self._judge(det, width, target)
            w = float(width) if width is not None else None
            self.log(f"[그리퍼] 닫기 목표 {target:.0f} mm · {force:.0f} N → 폭 {w} · 잡힘 비트 {det} → "
                     f"{'잡음' if ok else '빈손'}")
            if getattr(self, "_abandon", False):         # 닫는 도중 정지: 실행기는 결과를 안 받음 → 모르는 채 들지 않게
                self._abandon = False
                self._result = None
                if ok:                                     # 그 자리(정지 직후, 관찰 이동은 그리퍼가 끝날 때까지 안 함)에서 다시 엶
                    ow = self.pick_open_mm or self.spec.max_open_mm
                    self.log(f"[그리퍼] 정지 뒤 끝난 닫기가 물건을 잡음 → 그 자리에서 다시 엶 {ow:.0f} mm")
                    self.gripper.open(ow)
                    self.width = ow
                else:
                    self.log("[그리퍼] 정지 뒤 끝난 닫기 (빈손) → 결과 버림")
                return
            self._result = (ok, w if w is not None else 0.0)
        job.kind = "close"
        self._submit(job)

    def cancel_grip(self) -> None:
        """정지 · 단계 취소: 아직 시작 안 한 닫기는 버리고, 닫는 중이면 끝난 뒤 결과를 버림(잡혔으면 다시 엶).
        열기 명령은 그대로 둔다."""
        import queue
        keep = []
        while True:
            try:
                job = self._gq.get_nowait()
            except queue.Empty:
                break
            if getattr(job, "kind", "") == "close":
                with self._lock:
                    self._busy -= 1
                self.log("[그리퍼] 정지: 아직 시작 안 한 닫기 취소")
            else:
                keep.append(job)
        for job in keep:
            self._gq.put(job)
        if self.gripper_busy():
            self._abandon = True                           # 지금 도는 것이 닫기면 끝난 뒤 버림 (열기면 다음 grip_begin 이 지움)

    def grip_result(self):
        """닫기가 끝났으면 (잡힘, 폭), 아니면 None."""
        if self.gripper_busy():
            return None
        r = self._result
        if r is not None:
            self.holding = r[0]
            self.width = r[1] if r[1] else self.close_width_mm
            self.pick_open_mm = None if r[0] else self.pick_open_mm
        return r

    def gripper_close(self) -> tuple[bool, float]:
        """동기 버전 (도구 · 시험용). 제어 주기 안에서는 grip_begin · grip_result 를 쓴다."""
        self.grip_begin()
        while self.gripper_busy():
            time.sleep(0.01)
        return self.grip_result()

    def _judge(self, det, width, target) -> bool:
        mode = getattr(self.gripper, "detect_mode", "strict")
        if det is False and mode == "strict":
            return False
        if (self.spec.wide_tol_mm > 0.0 and target > 0.0 and width is not None     # 기본 끔 · 목표 모르면(0) 안 봄
                and float(width) > target + self.spec.wide_tol_mm):
            self.log(f"[그리퍼] 폭 {float(width):.1f} 이 목표 {target:.0f} + {self.spec.wide_tol_mm:.0f} 보다 넓음 → 물건이 아닌 "
                     f"곳(작업대 · 모서리)에 막힘으로 봄 → 빈손 (잡힘 비트 {det})")
            return False
        if det is True:
            return True
        if width is not None and float(width) < target - self.spec.empty_tol_mm:
            return False                                 # 목표보다 더 닫힘 → 빈손
        return True                                      # 판단 못 함 (가상 · 디지털): 잡은 것으로 보고 집기 확인 · 놓임 확인에 맡김

    def _detect(self):
        if not hasattr(self.gripper, "grip_detected"):
            return None
        try:
            return self.gripper.grip_detected()
        except Exception:
            return None

    def _read_width(self):
        f = getattr(self.gripper, "read_width_mm", None)
        if f is None:
            return None
        try:
            w = f()
            return None if w is None else float(w)
        except Exception:
            return None

    def grip_held(self):
        """운반 중 잡힘 신호 (그리퍼 스레드가 읽어 둔 값). 모르면 None (판정 안 함)."""
        return self._held_bit if self.holding else None

    def _gripper_loop(self) -> None:
        import queue
        next_poll = 0.0
        while not self._closing:
            try:
                job = self._gq.get(timeout=0.05)
            except queue.Empty:
                if self.holding and time.monotonic() >= next_poll:
                    next_poll = time.monotonic() + self.grip_poll_s
                    t_p = time.monotonic()
                    det = self._detect()
                    w = self._read_width()
                    dp = time.monotonic() - t_p                    # [진단] Modbus 읽기 두 번에 걸린 시간
                    dg = self.diag_poll
                    dg["n"] += 1
                    dg["last_s"], dg["max_s"], dg["det"], dg["w"] = dp, max(dg["max_s"], dp), det, w
                    if self.holding:
                        held = None if det is None else bool(det)
                        if w is not None and self.width and abs(w - self.width) > self.drop_width_mm:
                            held = False                  # 폭이 바뀜 (빠짐 · 미끄러짐) → 잡힘 비트보다 우선
                        self._held_bit = held
                continue
            try:
                job()
            except Exception as e:                       # 그리퍼 오류: 빈손으로 (실행기가 GRASP_FAILED → 사람 확인)
                self.log(f"[그리퍼] 오류: {e!r}")
                self._result = (False, 0.0)
            finally:
                with self._lock:
                    self._busy -= 1

    def close(self) -> None:
        self._closing = True
