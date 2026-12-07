"""시뮬 고장 주입: 실제 로봇처럼 인식 · 집기 · 동작 · 적재 실패가 나오게 한다 (2026-12-02). 실제 로봇에는 쓰지 않는다.

환경 변수 SIM_FAULTS 로 정한다 (시뮬 노드 · 인식 노드가 같이 읽음).
  off   고장 없음 (예전과 같음)
  real  실제 로봇에서 볼 법한 정도 (auto 기본)
  hard  real 의 약 2배 (실패에서 더 많이 배우게)
  JSON  {"miss": 0.05, "slip": 0.1} 처럼 real 에서 바꿀 것만
SIM_FAULT_SEED 를 주면 같은 순서로 재현된다.

주입하는 것과 결과로 나오는 실패
  인식 miss · shift_px          가끔 한 장면에서 못 봄 (안정될 때까지 더 찍음) / 물건마다 위치가 어긋남(놓을 때마다 새로) → 집기 실패 · 놓은 뒤 확인 실패
                               (다른 물건으로 보는 경우는 넣지 않음: 주문 전 조합 확인에서 걸려 에포크로 세지 않음)
  집기 grip_mu · slip           손가락 마찰을 매번 바꿈 / 가끔 아주 미끄럽게 → 놓침 · 옮기다 떨어뜨림
  동작 abort · ik               움직이다 멈춤 / 갈 수 없는 자세 → 작업 멈춤
  적재 offset_mm · box_mm · box_deg  손끝 위치 오차(집기 · 놓기마다) / 상자 자리 오차 → 걸림 · 상자 밖 · 기울어짐
"""
import json
import math
import os
import random
import threading

LEVELS = {
    "off": dict(miss=0.0, shift_px=0.0, grip_mu=(1.5, 1.5), slip=0.0, abort=0.0, ik=0.0,
                offset_mm=0.0, box_mm=0.0, box_deg=0.0),
    # 물건 하나에 움직임이 약 8~10번 → abort 0.003 이면 물건당 약 3%
    "real": dict(miss=0.03, shift_px=3.0, grip_mu=(0.5, 1.5), slip=0.03, abort=0.003, ik=0.002,
                 offset_mm=2.0, box_mm=2.0, box_deg=0.5),
    "hard": dict(miss=0.06, shift_px=6.0, grip_mu=(0.3, 1.5), slip=0.08, abort=0.006, ik=0.005,
                 offset_mm=4.0, box_mm=4.0, box_deg=1.0),
}
SLIP_MU = 0.15                     # 미끄러짐을 주입할 때 손가락 마찰


def rates(text=None):
    text = (os.environ.get("SIM_FAULTS", "off") if text is None else text).strip() or "off"
    if text in LEVELS:
        return dict(LEVELS[text])
    out = dict(LEVELS["real"])
    extra = json.loads(text)
    bad = set(extra) - set(out)
    if bad:
        raise ValueError(f"SIM_FAULTS 에 모르는 항목 {sorted(bad)}. 가능: {sorted(out)}")
    out.update({k: tuple(v) if isinstance(v, list) else v for k, v in extra.items()})
    return out


class Faults:
    def __init__(self, text=None, seed=None, log=print):
        self.r = rates(text)
        seed = os.environ.get("SIM_FAULT_SEED") if seed is None else seed
        self.rng, self.lock, self.log = random.Random(None if seed in (None, "") else int(seed)), threading.Lock(), log
        self.on = any(v for k, v in self.r.items() if k != "grip_mu") or self.r["grip_mu"][0] != self.r["grip_mu"][1]
        self.offset, self.item_shift = (0.0, 0.0), {}
        self.count, self.events = {}, []       # events: 이번 장면에서 일어난 고장 (실패 원인 판정용, /sim/state 로 나감)

    def _hit(self, key, stage=""):
        with self.lock:
            hit = self.rng.random() < self.r[key]
        if hit:
            import time
            self.count[key] = self.count.get(key, 0) + 1
            self.events = (self.events + [{"kind": key, "t": round(time.time(), 3), "stage": stage}])[-50:]   # stage: 놓는 단계였는지 (자리 선택 실행 여부)
            self.log(f"[시뮬 고장] {key} (누적 {self.count[key]})")
        return hit

    def gauss(self, sigma):
        with self.lock:
            return self.rng.gauss(0.0, sigma) if sigma > 0 else 0.0

    def new_scene(self):
        self.events = []

    # 동작
    def abort(self, stage=""):
        return stage != "home" and self._hit("abort", stage)        # home 으로 돌아가는 동작은 멈추지 않음 (다음 에포크가 막히지 않게)

    def ik(self, stage=""):
        return self._hit("ik", stage)

    def new_offset(self):
        """집기 · 놓기를 시작할 때마다 손끝 위치 오차를 새로 뽑는다 (한 동작 안에서는 같음)."""
        s = self.r["offset_mm"]
        self.offset = (self.gauss(s), self.gauss(s))
        return self.offset

    def shift(self, posx):
        if not self.r["offset_mm"]:
            return list(posx)
        x, y, *rest = posx
        return [x + self.offset[0], y + self.offset[1], *rest]

    # 집기
    def grip_mu(self):
        """이번에 쥘 때의 손가락 마찰. 가끔 미끄러짐."""
        if self._hit("slip"):
            return SLIP_MU
        lo, hi = self.r["grip_mu"]
        with self.lock:
            return self.rng.uniform(lo, hi)

    # 상자
    def box(self, xyz_m, yaw):
        s, d = self.r["box_mm"] / 1000, math.radians(self.r["box_deg"])
        return [xyz_m[0] + self.gauss(s), xyz_m[1] + self.gauss(s), xyz_m[2]], yaw + self.gauss(d)

    # 인식 (정답 인식 CV=truth 에만. YOLO 는 원래 틀림)
    def detections(self, found, spawn=0):
        """found: [(물건 번호, 이름, 마스크)]. 장면마다 가끔 빠뜨리고, 물건마다 정한 만큼 마스크를 옮긴다.
        spawn: 물건을 새로 놓은 횟수 (바뀌면 위치 오차를 새로 뽑음)."""
        import numpy as np
        out = []
        for key, name, mask in found:
            if self._hit("miss"):
                continue
            s = self.r["shift_px"]
            if s:
                if (spawn, key) not in self.item_shift:
                    self.item_shift = {k: v for k, v in self.item_shift.items() if k[0] == spawn}
                    self.item_shift[(spawn, key)] = (int(round(self.gauss(s))), int(round(self.gauss(s))))
                dx, dy = self.item_shift[(spawn, key)]
                mask = np.roll(np.roll(mask, dy, axis=0), dx, axis=1)
            out.append((name, mask))
        return out
