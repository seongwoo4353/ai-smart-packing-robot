"""쥐는 순간 팔에 걸리는 힘 보기 (확인용, 동작은 바꾸지 않음). pick_test -p grip_debug:=true.

왜: RG2 는 우리가 준 힘 상한(rg2_force)에 닿으면 스스로 멈추지만, 실제로 얼마나 쥐었는지는 읽을 수 없다
    (두산 Modbus 로 폭 · 상태가 0.0, 트러블슈팅 C1). 대신 팔의 관절 토크 센서로 TCP 에 걸린 바깥 힘을 본다.

두산 API: get_tool_force(ref=DR_BASE) → [Fx, Fy, Fz, Mx, My, Mz] (N, Nm). 실패하면 −1 (리스트 아님)

읽는 때 (on_step 훅: 각 단계 실행 직전에 불림)
  ① 쥐기 단계 직전           기준값
  ② 그리퍼가 닫히는 동안       그리퍼의 '기다리기(sleep)' 를 '읽으면서 기다리기' 로 잠깐 바꿔 period_s 마다
  ③ 쥐기 다음 단계 직전       쥔 뒤 (RG2 가 멈춘 상태)
  ④ 그다음 단계 직전          처음 천천히 든 뒤

보는 법 (기준값과의 차이 ΔFz)
  쥔 뒤 |ΔFz| 가 수 N  → 손끝이 작업대를 누르는 중 (닫히면서 손끝이 내려와 작업대에 닿음)
  쥔 뒤 ≈ 0, 든 뒤 물건 무게만큼 → 쥐고 들었음
  쥔 뒤 ≈ 0, 든 뒤 ≈ 0        → 들 때 놓침 (쥐는 힘 부족)
센서 오차는 1 ~ 2 N 정도로 본다 [추정] → 물건 무게(1 N 이하)는 묻힐 수 있다.
"""
from __future__ import annotations

import time
from typing import Callable

from .motion_steps import GRIPPER_GRIP, Step

FZ = 2                      # get_tool_force 결과에서 Fz 자리


class GripForceProbe:
    """on_step 훅. robot 은 tool_force() 를, gripper 는 sleep 속성을 가지면 된다."""

    def __init__(self, robot, gripper, log: Callable[[str], None], period_s: float = 0.05,
                 clock: Callable[[], float] = time.monotonic,
                 sleep: Callable[[float], None] = time.sleep):
        self._robot, self._gripper, self._log = robot, gripper, log
        self._period_s, self._clock, self._sleep = period_s, clock, sleep
        self._baseline: list[float] | None = None
        self._samples: list[tuple[float, list[float]]] = []
        self._after: list[tuple[str, list[float] | None]] = []
        self._steps_after_grip = -1          # −1: 쥐기 전, 0: 방금 쥠, 1: 한 단계 지남

    # ------------------------------------------------ on_step 훅
    def __call__(self, step: Step) -> None:
        if step.kind == GRIPPER_GRIP:
            self._start(step)
        elif self._steps_after_grip >= 0:
            self._record_after()

    def _start(self, step: Step) -> None:
        self._baseline = self._read()
        self._samples, self._after, self._steps_after_grip = [], [], 0
        original_sleep = getattr(self._gripper, 'sleep', None)
        if original_sleep is not None:               # 기다리지 않는 그리퍼(가상)는 닫는 동안을 못 봄

            def sampling_sleep(seconds: float) -> None:
                self._sample_for(seconds)
                self._gripper.sleep = original_sleep  # 쥐기 한 번만 바꾼다
            self._gripper.sleep = sampling_sleep
        self._log(f'  🔍 힘 확인 시작 ({step.label}, 목표 폭 {step.width_mm:.0f} mm · '
                  f'{step.force_n:.0f} N): 기준 {_fmt(self._baseline)}')

    def _record_after(self) -> None:
        label = '쥔 뒤' if self._steps_after_grip == 0 else '처음 든 뒤'
        self._after.append((label, self._read()))
        self._steps_after_grip += 1
        if self._steps_after_grip == 2:
            self._report()
            self._steps_after_grip = -1

    # ------------------------------------------------ 읽기
    def _read(self) -> list[float] | None:
        try:
            force = self._robot.tool_force()
        except Exception as e:          # 확인용이므로 동작은 멈추지 않는다
            self._log(f'  🔍 힘 읽기 실패: {e}')
            return None
        return force

    def _sample_for(self, seconds: float) -> None:
        start = self._clock()
        while True:
            t = self._clock() - start
            if t >= seconds:
                return
            force = self._read()
            if force is not None:
                self._samples.append((t, force))
            self._sleep(min(self._period_s, max(seconds - (self._clock() - start), 0.0)))

    # ------------------------------------------------ 보고
    def _report(self) -> None:
        base = self._baseline
        if base is None:
            self._log('  🔍 기준값을 못 읽어 비교할 수 없음')
            return
        series = ' '.join(f'{t:.2f}s:{f[FZ] - base[FZ]:+.1f}' for t, f in self._samples)
        self._log(f'  🔍 닫는 동안 ΔFz (N, 기준 대비): {series or "읽은 값 없음"}')
        if self._samples:
            peak = max(self._samples, key=lambda s: abs(s[1][FZ] - base[FZ]))
            self._log(f'  🔍 닫는 동안 가장 큰 ΔFz {peak[1][FZ] - base[FZ]:+.1f} N ({peak[0]:.2f}s)')
        for label, force in self._after:
            delta = '못 읽음' if force is None else f'ΔFz {force[FZ] - base[FZ]:+.1f} N'
            self._log(f'  🔍 {label}: {delta}  {_fmt(force)}')


def _fmt(force: list[float] | None) -> str:
    if force is None:
        return '(못 읽음)'
    return 'F[' + ', '.join(f'{v:.1f}' for v in force[:3]) + '] N'
