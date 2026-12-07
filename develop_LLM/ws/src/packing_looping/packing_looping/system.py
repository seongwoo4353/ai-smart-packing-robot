"""조립: 버스 하나에 지휘 · 감시 · 작업자를 잇고, 가상 시계로 돌린다 (시뮬 · 시험용).

한 주기 = 감시 tick → 동작 tick → 시계 dt 전진. 같은 입력이면 항상 같은 결과.
실물에서는 이 파일 대신 ROS 노드들이 같은 부품을 각자 잇는다 (RosBus — 아직 없음).
"""
from __future__ import annotations

from dataclasses import dataclass, replace
from typing import Callable

from .box_check import BoxCheckConfig
from .box_locate.locator import BoxLocateConfig
from .box_locate.log import attach as attach_box_log
from .bus import InProcBus
from .conductor import Conductor, ConductorConfig
from .contracts import TERMINAL, Ev, Event, Stage
from .judge import Judge, JudgeConfig
from .monitor import Monitor, MonitorConfig
from .ports import MotionPort, PerceptionPort, PlannerPort, VerifierPort
from .llm.policy import PolicyWorker
from .llm.recover import RecoverHarness
from .llm.recover_worker import RecoverWorker
from .workers import BoxCheckWorker, MotionWorker, PerceptionWorker, PickCheckWorker, PlannerWorker, VerifyWorker


class SimClock:
    def __init__(self, t: float = 0.0):
        self.t = t

    def __call__(self) -> float:
        return self.t


@dataclass(frozen=True)
class PerceptionConfig:
    settle_s: float = 0.5        # 관측 요청 뒤 이만큼 지나 찍힌 장면을 기다림 (트랙 확정) [미정]
    timeout_s: float = 3.0       # 이 안에 새 관측이 없으면 SCENE_STALE 알림 (고장 감지만, 계속 기다림) [미정]


@dataclass(frozen=True)
class PickCheckConfig:
    """다음 물체 집기 전 확인 (workers.PickCheckWorker · adapters.TrackerPerception.pick_status). 전부 튜닝 필요 값."""
    fresh_age_s: float = 8.0       # 이 안에 느릴 때 실제 검출됐으면 '최근 양질 관측' → 이동 없이 집기 [튜닝]
    min_still_frames: int = 3      # 요청(또는 이동 도착 + settle) 뒤 정지 프레임이 이만큼 와도 안 보이면 의심 [튜닝]
    settle_s: float = 0.4          # 시점 이동 도착 뒤 멈춰서 기다릴 시간 (흐림 · 진동) [튜닝]
    p_min: float = 0.8             # 트랙 존재 확률 하한 [튜닝]
    shift_tol_mm: float = 25.0     # 계획 때 위치(pick_xyz)에서 이만큼 넘게 바뀌면 재확인 [튜닝]
    max_looks_item: int = 3        # 물건당 시점 이동 상한 (다시 찾기: 바로 위 · 작업대 전체 · 가장자리) [튜닝]
    max_looks_order: int = 6       # 주문당 전체 상한 [튜닝]
    frame_timeout_s: float = 3.0   # 판정할 새 프레임이 이만큼 없으면 고장 알림 (알림만, 계속 기다림) [튜닝]


@dataclass(frozen=True)
class RecoverConfig:
    """LLM 복구 (docs/2026-12-03-LLM복구-설계.md 7장). 끄면 지금처럼 사람을 부름."""
    enabled: bool = False
    llm: bool = False             # False: 코드 규칙 + 안전 기본값만 (비교 기준)
    model: str = "gpt-4o-mini"
    timeout_s: float = 8.0
    max_llm_calls: int = 6        # 주문당
    max_per_item: int = 2         # (상황, 물건) 당 복구 상한
    max_per_order: int = 6        # 주문당 복구 상한


@dataclass(frozen=True)
class SystemConfig:
    dt: float = 0.02
    perception: PerceptionConfig = PerceptionConfig()
    conductor: ConductorConfig = ConductorConfig()
    check: PickCheckConfig = PickCheckConfig()
    judge: JudgeConfig = JudgeConfig()
    monitor: MonitorConfig = MonitorConfig()
    box: BoxCheckConfig = BoxCheckConfig()
    locate: BoxLocateConfig = BoxLocateConfig()   # 상자 찾기 (docs/2026-12-03-상자찾기-설계.md). 실물 노드가 켬
    safety: dict | None = None                    # robot.yaml safety (상자 따라간 뒤 놓을 자리 도달 검사)
    seed_boxes: tuple = ()                        # config/mongo_seed.json boxes (빈 상자 종류 확인)
    recover: RecoverConfig = RecoverConfig()      # LLM 복구 (기본 끔)


class System:
    def __init__(self, perception: PerceptionPort, planner: PlannerPort, motion: MotionPort,
                 verifier: VerifierPort, cfg: SystemConfig = SystemConfig(), decider=None,
                 clock: Callable[[], float] | None = None, bus: InProcBus | None = None, runner=None,
                 recover_complete: Callable[[str], str] | None = None, recover_runner=None):
        """clock · bus 를 안 주면 가상 시계 · InProcBus (시뮬 · 시험). 실물 노드는 실제 시계 · RosBus 를 준다."""
        if cfg.conductor.recover != cfg.recover.enabled:   # 지휘의 복구 켜짐은 recover 설정을 따름
            cfg = replace(cfg, conductor=replace(cfg.conductor, recover=cfg.recover.enabled))
        self.cfg = cfg
        self.clock = clock or SimClock()
        self.hooks: list[Callable[[float, float], None]] = []   # 주기마다 부를 현장 (가상 로봇 · 카메라)
        self.bus = bus if bus is not None else InProcBus()
        # 구독 순서 = 같은 사건을 받는 순서. 지휘를 먼저 둔다.
        self.conductor = Conductor(self.bus, self.clock, cfg.conductor)
        self.monitor = Monitor(self.bus, perception, Judge(cfg.judge), self.clock, cfg.monitor)
        self.monitor.camera_blind = getattr(motion, "camera_blind", None)   # 하강 ~ 위로 빼기: 카메라 판정 안 함 (12-04)
        self.motion = MotionWorker(self.bus, motion, self.clock, perception, cfg.judge.stale_s)
        self.perception = PerceptionWorker(self.bus, perception, self.clock, cfg.perception.settle_s,
                                           cfg.perception.timeout_s, motion=motion)
        self.planner = PlannerWorker(self.bus, planner, self.clock, runner)
        VerifyWorker(self.bus, verifier, perception, self.clock)
        self.check = PickCheckWorker(self.bus, perception, motion, self.clock, cfg.check)
        self.box_log = attach_box_log(self.bus, self.clock) if cfg.locate.enabled else None   # 상자 찾기 기록 (Ev.BOX_EVENT)
        self.box = BoxCheckWorker(self.bus, perception, motion, self.clock, cfg.box, locate_cfg=cfg.locate,
                                  planner=planner, safety=cfg.safety, seed_boxes=cfg.seed_boxes, log=self.box_log)
        self.policy = PolicyWorker(self.bus, self.clock, decider) if cfg.conductor.policy else None
        rc = cfg.recover
        self.recover = RecoverWorker(self.bus, self.clock, RecoverHarness(
            recover_complete if rc.llm else None, max_llm_calls=rc.max_llm_calls, timeout_s=rc.timeout_s,
            max_per_item=rc.max_per_item, max_per_order=rc.max_per_order), recover_runner) if rc.enabled else None

    # ---------------------------------------------------------------- 바깥 입력
    def send(self, kind: str, data: object = None, order_id: str = "") -> None:
        self.bus.publish(kind, Event(kind, self.clock(), order_id, 0, data))

    def order(self, items: dict[str, int], order_id: str = "o1") -> None:
        self.send(Ev.ORDER, {"items": items}, order_id)

    # ---------------------------------------------------------------- 돌리기
    def tick(self) -> None:
        """한 주기. 순서: 사건 결과(관측 요청 완료) → 감시 → 동작 → 현장. 노드는 이 앞에 RosBus.pump (받은 사건 먼저)."""
        self.perception.tick()
        self.check.tick()
        self.box.tick()
        self.monitor.tick()
        self.motion.tick(self.cfg.dt)
        for h in self.hooks:
            h(self.clock(), self.cfg.dt)
        if isinstance(self.clock, SimClock):
            self.clock.t = round(self.clock.t + self.cfg.dt, 9)

    def run(self, until: Callable[["System"], bool] | None = None, t_max: float = 30.0) -> Stage:
        until = until or (lambda s: s.conductor.stage in TERMINAL)
        end = self.clock.t + t_max
        while self.clock.t < end and not until(self):
            self.tick()
        return self.conductor.stage

    def stages(self) -> list[str]:
        return [m.data["to"] for tp, m in self.bus.log if tp == Ev.STAGE]

    def conductor_why(self) -> str:
        """마지막 단계 소식의 이유 (화면 · 시험)."""
        return next((m.data["why"] for tp, m in reversed(self.bus.log) if tp == Ev.STAGE), "")
