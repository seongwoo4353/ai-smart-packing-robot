"""화면에 보낼 '지금 동작' 을 만드는 곳 (FastAPI 와 무관, 시험 가능).

FlowBus       노드 이동 · 기록 · 튜너 소식을 순서 번호(seq)와 함께 쌓아 두고, 화면(SSE)이 since(seq) 로 가져감
SimOrderFeed  가상 주문 1건: 주문 → 계획 → 확인 → 물건마다 run_pick(trace) → 놓기 → 끝.
              run_pick 의 가상 시각을 실제 시각에 맞춰(speed 배) 흘려 보내 사람이 눈으로 따라갈 수 있게 한다.
              판정 숫자는 저장소(DB) 값을 쓴다 → 개발자 화면에서 고치면 다음 데모에 바로 반영.
TunerRunner   저장소 값에서 시작해 가상 고장 에피소드로 OnlineTuner 를 돌리고, 받아들인 값을 저장소에 씀.
              (실물에서는 같은 OnlineTuner 에 실물 에피소드 기록을 넣는다)
RosFlowFeed   실물 · 에뮬레이터: /pack/flow (std_msgs/String, JSON {"node": .., "data": {..}}) 를 받아 그대로 올림.
              새 구조 노드(pack_ros)가 이 토픽을 낼 예정 [확인 안 함: pack_ros 아직 없음].
              혼자 돌 때는 자기 rclpy 노드를 만들고(start), web_ui 안에 붙을 때는 web_ui 노드에 구독만 단다(attach).
'decision' 소식 = 하네스 판단 하나 (LLM 지휘 화면). 데모 · 사건 시험 · /orchestrator/decision [제안] 에서 옴.
"""
from __future__ import annotations

import json
import math
import threading
import time
from collections import deque

import numpy as np

ORDER_DELAY_S = 0.7          # 주문 · 계획 · 확인 같은 큰 단계를 화면에 보여 주는 시간 (가상)
COALESCE_S = 0.08            # 같은 노드에 머무는 동안 값 갱신은 이 간격으로만 보냄
LOG_NODES = {"order", "plan", "confirm", "next", "pick", "q_grasped", "fail_grasp", "place", "q_placed",
             "fail_place", "done", "start", "ev_hand", "ev_moved", "ev_gone", "stop_commit", "grasp", "measure",
             "q_remain"}


def clean(o):
    """JSON 으로 못 보내는 NaN · inf · numpy 값을 정리."""
    if isinstance(o, dict):
        return {str(k): clean(v) for k, v in o.items()}
    if isinstance(o, (list, tuple)):
        return [clean(v) for v in o]
    if isinstance(o, (np.floating, float)):
        f = float(o)
        return f if math.isfinite(f) else None
    if isinstance(o, np.integer):
        return int(o)
    if isinstance(o, np.bool_):
        return bool(o)
    return o


class FlowBus:
    def __init__(self, maxlen: int = 4000):
        self._lock = threading.Lock()
        self._ev: deque[dict] = deque(maxlen=maxlen)
        self.seq = 0
        self.node: str | None = None
        self.data: dict = {}
        self.context: dict = {}
        self.struct: dict | None = None      # 마지막 'struct' 소식 (세부 흐름도를 열자마자 빛내기)

    def publish(self, type_: str, **fields) -> dict:
        with self._lock:
            self.seq += 1
            ev = clean({"seq": self.seq, "type": type_, "wall": time.time(), **fields})
            if type_ == "node":
                ev["prev"] = self.node
                self.node = ev["node"]
                self.data = ev.get("data", {})
            elif type_ == "context":
                self.context.update(ev.get("data", {}))
            elif type_ == "struct":
                self.struct = ev
            self._ev.append(ev)
            return ev

    def since(self, seq: int, limit: int = 500) -> list[dict]:
        with self._lock:
            return [e for e in self._ev if e["seq"] > seq][:limit]

    def snapshot(self) -> dict:
        with self._lock:
            return {"seq": self.seq, "node": self.node, "data": self.data, "context": self.context,
                    "struct": self.struct}


class _Stop(Exception):
    pass


class _Worker:
    def __init__(self):
        self._stop = threading.Event()
        self._thread: threading.Thread | None = None

    @property
    def running(self) -> bool:
        return self._thread is not None and self._thread.is_alive()

    def start(self) -> None:
        if self.running:
            raise RuntimeError("이미 돌고 있습니다")
        self._stop.clear()
        self._thread = threading.Thread(target=self._safe_run, daemon=True)
        self._thread.start()

    def stop(self, wait: float = 2.0) -> None:
        self._stop.set()
        if self._thread is not None:
            self._thread.join(wait)

    def join(self, timeout: float | None = None) -> None:
        if self._thread is not None:
            self._thread.join(timeout)

    def _safe_run(self) -> None:
        try:
            self.run()
        except _Stop:
            pass

    def run(self) -> None: ...


class SimOrderFeed(_Worker):
    def __init__(self, bus: FlowBus, params: dict, items: int = 3, faults: list[str] | None = None,
                 speed: float = 0.5, seed: int = 0, llm: str = "none"):
        super().__init__()
        self.bus, self.params, self.items = bus, dict(params), int(items)
        self.llm = llm or "none"            # 하네스 LLM 자리: none (실물 지금과 같음) · 가짜 (orchestra.FAKE_LLMS)
        self.speed = max(0.05, float(speed))
        rng = np.random.default_rng(seed)
        from pack_sim.bench import KINDS
        self.faults = [f if f in KINDS else str(rng.choice(KINDS)) for f in
                       (list(faults or []) + ["random"] * self.items)[:self.items]]
        self.seed = seed
        self.results: list[dict] = []

    def _wait(self, sec: float) -> None:
        if self._stop.wait(max(0.0, sec)):
            raise _Stop

    def _node(self, node: str, **data) -> None:
        self.bus.publish("node", node=node, data=data)
        if node in LOG_NODES:
            self.bus.publish("log", node=node, data=data)

    def _big(self, node: str, **data) -> None:
        self._node(node, **data)
        self._wait(ORDER_DELAY_S / self.speed)

    def run(self) -> None:
        from pack_core.world.scene import Scene
        from pack_sim.bench import JELLY, OREO, sample_fault
        from pack_sim.episode import run_pick
        from pack_sim.tune import episode_config
        from pack_sim.world import SimWorld

        from .orchestra import decider_for

        n = self.items
        self.bus.publish("context", data={"running": True, "items": n, "faults": self.faults, "params": self.params,
                                          "speed": self.speed, "item": 0, "fault": None, "llm": self.llm})
        try:
            self._big("order", items=n)
            self._big("plan", box="B002", items=n)
            self._big("confirm", ok=True)
            for i, kind in enumerate(self.faults):
                self.bus.publish("context", data={"item": i + 1, "fault": kind})
                self._big("next", item=i + 1, of=n, fault=kind)
                self._big("pick", item=i + 1)
                rng = np.random.default_rng(self.seed + i)
                world = SimWorld(Scene(0.0, [OREO, JELLY]), sample_fault(kind, rng), seed=self.seed + i)
                t0 = time.monotonic()
                last = {"node": None, "wall": 0.0}

                def trace(node: str, t_sim: float, data: dict) -> None:
                    self._wait(t0 + t_sim / self.speed - time.monotonic())
                    now = time.monotonic()
                    if node == last["node"] and now - last["wall"] < COALESCE_S:
                        return
                    if world.fired and "fault" not in last:
                        last["fault"] = True
                        self.bus.publish("log", node="fault", data={"what": world.fired[-1], "kind": kind})
                    last["node"], last["wall"] = node, now
                    self._node(node, t_sim=round(t_sim, 2), **data)

                cfg = episode_config(self.params)
                cfg.trace = trace
                cfg.decider = decider_for(self.llm)
                cfg.on_decision = lambda rec, k=i + 1: self.bus.publish(
                    "decision", data={**rec, "item_no": k, "src": "데모", "llm": self.llm})
                r = run_pick(world, Scene(0.0, [OREO, JELLY]), "OREO#1", cfg)
                self.results.append({"item": i + 1, "fault": kind, "reason": r.reason, "success": r.success,
                                     "frames": r.frames, "t": round(r.t, 2)})
                self._big("pick", item=i + 1, result=r.reason, frames=r.frames)
                self._big("q_grasped", ok=r.success)
                if r.success:
                    self._big("place", item=i + 1)
                    self._big("q_placed", ok=True)
                    self._big("q_remain", left=n - i - 1)
                else:
                    self._big("fail_grasp", reason=r.reason)
                    if i == n - 1:                      # C → ④ 다음 물건 → 남은 물건 없음 → 끝
                        self._big("next", left=0)
            self._big("done", results=self.results)
        finally:
            self.bus.publish("context", data={"running": False})


# ---------------------------------------------------------------- 새 지휘 가상 데모 (구조 화면, 2026-12-01)
# 상황 = pack_sim/scenarios.py (데모 · 시험 · S5 비교표가 같이 씀)
from pack_sim.scenarios import SCENARIOS as DEMO_CASES  # noqa: E402


def _demo_world(case: dict, seed: int):
    from pack_sim.scenarios import CATALOG, objects
    from pack_core.world.scene import Scene
    from pack_sim.world import Fault, SimWorld

    objs, order = objects(case)
    faults = [Fault(kind, obj, **kw) for kind, obj, kw in case.get("faults", [])]
    return SimWorld(Scene(0.0, objs), faults=faults, seed=seed), dict(CATALOG), order


class ConductorFeed(_Worker):
    """새 지휘(Conductor) 가상 주문 1건을 돌리며 단계마다 'struct' 소식을 낸다 (구조 화면 빛내기).
    속도 맞춤: 가상 시각 t 를 실제 시각 t / speed 에 맞춘다 (현장 advance 를 감싸서 기다림 → 멈추면 바로 끝).
    소식: struct (struct_map.struct_for + t) · residual · order_done · decision (data= 안에)."""

    def __init__(self, bus: FlowBus, case: str = "normal", speed: float = 1.0, seed: int = 1):
        super().__init__()
        if case not in DEMO_CASES:
            raise ValueError(f"모르는 데모 상황: {case} ({' · '.join(DEMO_CASES)})")
        self.bus, self.case, self.seed = bus, case, seed
        self.speed = max(0.05, float(speed))
        self._last: tuple | None = None

    def _wait(self, sec: float) -> None:
        if self._stop.wait(max(0.0, sec)):
            raise _Stop

    def _publish_step(self, stage: str, data: dict) -> None:
        from .struct_map import struct_for
        if stage == "residual":
            self.bus.publish("residual", data=data)
            return
        if stage == "decision":
            self.bus.publish("decision", data={**data, "src": "데모"})
        if stage == "done":
            self.bus.publish("order_done", data=data)
        st = struct_for(stage, {**data, "field": "sim"})
        key = (tuple(st["impl"]), json.dumps(st["sub"], sort_keys=True), st.get("seg"), st.get("item"))
        if key == self._last:
            return
        self._last = key
        self.bus.publish("struct", t=data.get("t"), **st)

    def run(self) -> None:
        from pack_core.orchestrator.conductor import Conductor, ConductorConfig
        from pack_core.orchestrator.harness import LLMDecider
        from pack_core.planning.bin_packing import Box
        from pack_sim.field import SimField

        case = DEMO_CASES[self.case]
        world, cat, order = _demo_world(case, self.seed)
        fld = SimField(world)
        fld.robot.place_errors = list(case.get("place_errors", []))
        base_advance = fld.advance
        anchor = {"wall": time.monotonic(), "sim": fld.now(), "speed": self.speed}

        def paced(dt: float) -> None:
            base_advance(dt)
            if self.speed != anchor["speed"]:       # 속도를 바꾸면 그 순간부터 새 속도 (느리게 해도 멈추지 않게)
                anchor.update(wall=time.monotonic(), sim=fld.now(), speed=self.speed)
            self._wait(anchor["wall"] + (fld.now() - anchor["sim"]) / anchor["speed"] - time.monotonic())
        fld.advance = paced
        decider = None
        if case.get("llm"):
            act = case["llm"]
            decider = LLMDecider(lambda prompt: json.dumps({"action": act, "reason": "데모 가짜 LLM"}))
        boxes = [Box("S", (220.0, 190.0, 90.0)), Box("L", (340.0, 250.0, 210.0))]
        self.bus.publish("context", data={"running": True, "demo": True, "case": self.case, "case_name": case["name"],
                                          "speed": self.speed})
        try:
            c = Conductor(fld, cat, boxes, (450.0, -100.0, 0.0), ConductorConfig(), decider=decider,
                          on_step=self._publish_step)
            c.run(order)
        finally:
            self.bus.publish("context", data={"running": False, "demo": False})


class TunerRunner(_Worker):
    def __init__(self, bus: FlowBus, store, episodes: int = 200, batch: int = 8, proposer: str = "coordinate",
                 seed: int = 0):
        super().__init__()
        self.bus, self.store = bus, store
        self.episodes, self.batch, self.proposer, self.seed = int(episodes), int(batch), proposer, seed
        self.tuner = None
        self.done = 0

    def run(self) -> None:
        from pack_core.eval.tuner import OnlineTuner
        from pack_sim.tune import run_one

        vals, locked = self.store.tuning()
        self.tuner = t = OnlineTuner(vals, constraints=self.store.constraints(), objective=self.store.objective(),
                                     batch=self.batch, seed=self.seed, locked=locked, proposer=self.proposer,
                                     on_accept=lambda p: self.store.tuner_accept(p))
        rng = np.random.default_rng(self.seed + 100)
        mix = ["none"] * 5 + ["push", "remove", "hand", "late_push"]
        self.bus.publish("tune", state="start", data={"episodes": self.episodes, "proposer": self.proposer,
                                                      "locked": sorted(locked), "current": t.current})
        try:
            for i in range(self.episodes):
                if self._stop.is_set():
                    raise _Stop
                kind = str(rng.choice(mix))
                out = t.record(run_one(t.params(), kind, rng, self.seed + 1000 + i))
                self.done = i + 1
                if out in ("accept", "revert"):
                    h = t.history[-1]
                    self.bus.publish("tune", state=out, data={
                        "i": i + 1, "event": t.events[-1], "current": t.current,
                        "false_alarm": h["summary"]["all"]["false_alarm_rate"],
                        "frames": h["summary"]["all"]["frames_mean"], "safe": h["key"][0] == 0,
                        "feasible": h["key"][1] == 0})
                elif (i + 1) % 10 == 0:
                    self.bus.publish("tune", state="progress", data={"i": i + 1})
        finally:
            self.bus.publish("tune", state="end", data={"i": self.done, "current": t.current,
                                                        "events": t.events[-10:]})


# 실물 · 에뮬레이터: 지금 시스템(planner · pack_server)이 내는 것 → 흐름도 노드
#   /order · /voice/command       → ① 주문
#   /plan/preview (PackingPlan)   → ② 계획
#   /system/confirm               → ③ 사람이 확인
#   /pack feedback stage          → ④ ⑤ · 시작 · 다가가기 · 집기 · 집었나? · ⑥ 놓기 · 놓였나? · 남은 물건?
#   /pack status                  → 끝 (성공) / 못 집음 (실패 · 취소)
#   /alert                        → 기록만
# 지금 제어(pack_server)는 개루프라 '얼마나 자주 볼지 · 손목 카메라 보기 · 침입 · 밀림' 노드는 켜지지 않는다.
# 새 구조 제어(pack_ros)가 /pack/flow 를 내면 그 노드들도 켜짐.
STAGE_NODES = {
    "pre_grasp": ["start"],                          # 물건 위 접근점으로
    "grasp": ["approach"],                           # 내려가서 쥐기
    "lift": ["grasp", "pick", "q_grasped"],          # 쥐고 들어 올림 = 집기 끝, 집었다
    "pre_place": ["place"],
    "place": ["place"],
    "retreat": ["q_placed"],
}
STATUS_WORD = {4: "성공", 5: "취소", 6: "실패"}
DECISION_TOPIC = "/orchestrator/decision"     # [제안] 하네스 판단 (std_msgs/String JSON), 통합 확인 필요


class RealFlowMapper:
    """ROS 없이 시험 가능한 변환기. 각 on_* 은 [(node, data)] 를 돌려준다."""

    def __init__(self):
        self.inst = None
        self.done = 0
        self.total = 0
        self.stage = None

    def on_order(self, text: str, src: str = "order") -> list:
        self.inst, self.done, self.total, self.stage = None, 0, 0, None
        return [("order", {"from": src, "text": text[:80]})]

    def on_plan(self, order_id: str, box_id: str, n_items: int, is_replan: bool = False) -> list:
        self.total = n_items
        return [("plan", {"box": box_id, "items": n_items, "replan": is_replan, "order": order_id})]

    def on_confirm(self, text: str) -> list:
        return [("confirm", {"answer": text[:40]})]

    def on_feedback(self, inst: str, done: int, total: int, stage: str) -> list:
        out = []
        self.total = total or self.total
        if done > self.done:
            for _ in range(done - self.done):
                out.append(("q_remain", {"left": max(0, self.total - done)}))
            self.done = done
        if inst and inst != self.inst:
            self.inst, self.stage = inst, None
            out += [("next", {"item": done + 1, "of": self.total, "id": inst}), ("pick", {"id": inst})]
        if stage and stage != self.stage:
            self.stage = stage
            for n in STAGE_NODES.get(stage, []):
                out.append((n, {"stage": stage, "id": inst}))
        return out

    # 실물 Pack 피드백 단계 → 동작 세부 흐름도 칸
    FEEDBACK_MOT = {"pre_grasp": ["skill", "seg", "appr", "cmd"], "grasp": ["seg", "contact", "cmd"],
                    "lift": ["seg", "move", "cmd"], "pre_place": ["seg", "move", "cmd"],
                    "place": ["seg", "contact", "cmd"], "retreat": ["seg", "move", "cmd", "end"]}
    TOPIC_TEXT = {"/stt/text": "음성 받아 적기", "/order": "주문 받음", "/plan/preview": "배치 계획 미리 보기",
                  "/plan/confirm": "사용자 확인", "/pack/_action/feedback": "로봇 동작", "/pack/_action/status": "동작 결과",
                  "/perception/scene": "인식 장면 갱신", "/alert": "알림"}

    def struct_for_topic(self, topic: str, text: str = "") -> dict:
        """지금 있는 토픽 하나 → 구조도 칸 (설계 3-4). 새 구조 노드가 생기면 /pack/flow 의 struct 를 그대로 씀."""
        from .struct_map import ROS_TOPIC_STRUCT
        sub: dict = {}
        if topic == "/pack/_action/feedback":
            sub = {"mot": list(self.FEEDBACK_MOT.get(text, ["seg", "cmd"]))}
        elif topic == "/perception/scene":
            sub = {"perc": ["obs", "meas", "assoc", "kf"], "wm": ["conf"]}
        elif topic == "/plan/preview":
            sub = {"plan": ["match", "box", "pack", "order", "out"]}
        elif topic in ("/order", "/plan/confirm"):
            sub = {"orch": ["in", "state"]}
        word = self.TOPIC_TEXT.get(topic, topic)
        return {"impl": list(ROS_TOPIC_STRUCT.get(topic, [])), "sub": sub, "stage": "ros", "topic": topic,
                "text": f"{word}: {text[:60]}" if text else word}

    def on_status(self, code: int) -> list:
        if code == 4:
            out = [("q_remain", {"left": 0})] if self.stage and self.done < max(self.total, 1) else []
            self.inst, self.stage = None, None
            return out + [("done", {"result": "성공"})]
        if code in (5, 6):
            out = [("q_grasped", {"ok": False}), ("fail_grasp", {"reason": STATUS_WORD[code], "stage": self.stage})]
            self.inst, self.stage = None, None
            return out
        return []


def handle_flow_json(bus: FlowBus, text: str) -> None:
    """/pack/flow 한 줄 (새 구조 노드가 낼 것): {"struct": {...}} · {"loop": {"dt_ms", "lat_ms"}} · 예전 {"node", "data"}."""
    try:
        d = json.loads(text)
    except (ValueError, TypeError):
        return
    if not isinstance(d, dict):
        return
    if isinstance(d.get("struct"), dict):
        st = d["struct"]
        bus.publish("struct", impl=list(st.get("impl", [])), sub=dict(st.get("sub", {})),
                    text=str(st.get("text", "")), stage=str(st.get("stage", "ros")),
                    **{k: st[k] for k in ("item", "kind", "seg", "by") if k in st})
    if isinstance(d.get("loop"), dict):
        bus.publish("loop", data=d["loop"])
    if "node" in d:
        bus.publish("node", node=str(d["node"]), data=d.get("data", {}))
        if d["node"] in LOG_NODES:
            bus.publish("log", node=str(d["node"]), data=d.get("data", {}))


class RosFlowFeed(_Worker):
    """rclpy 가 있을 때만. 실물 시스템 토픽 + /pack/flow (새 구조) → 화면."""

    def __init__(self, bus: FlowBus, topic: str = "/pack/flow"):
        super().__init__()
        self.bus, self.topic = bus, topic
        self.mapper = RealFlowMapper()
        self.seen: dict[bytes, int] = {}

    def _emit(self, pairs) -> None:
        for node, data in pairs:
            self.bus.publish("node", node=node, data=data)
            if node in LOG_NODES:
                self.bus.publish("log", node=node, data=data)

    def _struct(self, topic: str, text: str = "") -> None:
        self.bus.publish("struct", **self.mapper.struct_for_topic(topic, text))

    def attach(self, node) -> None:
        """이미 돌고 있는 rclpy 노드(web_ui 의 UiBridge)에 구독만 단다. 스핀은 그 노드 쪽 executor 가 한다."""
        from rclpy.qos import DurabilityPolicy, QoSProfile
        from std_msgs.msg import String
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)

        def flow(msg):
            handle_flow_json(self.bus, msg.data)

        def decision(msg):      # [제안] 새 구조 제어(pack_ros)의 하네스가 판단마다 JSON 한 줄 (Harness.decisions 와 같은 모양)
            try:
                d = json.loads(msg.data)
                if isinstance(d, dict) and d.get("event"):
                    self.bus.publish("decision", data={**d, "src": "실물"})
            except ValueError:
                pass

        node.create_subscription(String, self.topic, flow, 50)
        node.create_subscription(String, DECISION_TOPIC, decision, 20)
        def order(m):
            self._emit(self.mapper.on_order(m.data, "order"))
            self._struct("/order")
        node.create_subscription(String, "/order", order, 10)
        node.create_subscription(String, "/stt/text", lambda m: self._struct("/stt/text", m.data), 10)
        node.create_subscription(String, "/perception/scene", lambda m: self._struct("/perception/scene"), latched)
        node.create_subscription(String, "/voice/command",
                                 lambda m: self._emit(self.mapper.on_order(m.data, "voice")), 10)
        def confirm(m):
            self._emit(self.mapper.on_confirm(m.data))
            self._struct("/plan/confirm")
        node.create_subscription(String, "/system/confirm", confirm, 10)

        def alert(m):
            try:
                d = json.loads(m.data)
            except ValueError:
                d = {"text": m.data}
            self.bus.publish("log", node="alert", data=d)
            self._struct("/alert", str(d.get("text", d.get("kind", "")))[:60] if isinstance(d, dict) else "")
        node.create_subscription(String, "/alert", alert, 10)
        try:
            from packing_interfaces.msg import PackingPlan
            def plan(m):
                self._emit(self.mapper.on_plan(m.order_id, m.box_id, len(m.items), bool(getattr(m, "is_replan", False))))
                self._struct("/plan/preview", f"상자 {m.box_id} · {len(m.items)}개")
            node.create_subscription(PackingPlan, "/plan/preview", plan, latched)
        except ImportError:
            self.bus.publish("log", node="alert", data={"text": "packing_interfaces 없음 → 계획 단계 표시 안 함"})
        try:
            from action_msgs.msg import GoalStatusArray
            from packing_interfaces.action import Pack

            def fb(m):
                f = m.feedback
                self._emit(self.mapper.on_feedback(f.current_instance_id, int(f.completed_items),
                                                   int(f.total_items), f.stage))
                self._struct("/pack/_action/feedback", f.stage)

            def status(m):
                for st in m.status_list:
                    gid = bytes(st.goal_info.goal_id.uuid)
                    if st.status in (4, 5, 6) and self.seen.get(gid) != st.status:
                        self.seen[gid] = st.status
                        self._emit(self.mapper.on_status(int(st.status)))
            node.create_subscription(Pack.Impl.FeedbackMessage, "/pack/_action/feedback", fb, 20)
            node.create_subscription(GoalStatusArray, "/pack/_action/status", status, latched)
        except ImportError:
            self.bus.publish("log", node="alert", data={"text": "packing_interfaces 없음 → 제어 단계 표시 안 함"})
        self.bus.publish("context", data={"running": True, "source": "ros"})

    def run(self) -> None:
        import rclpy
        rclpy.init(args=None)
        node = rclpy.create_node("pack_ui_flow")
        self.attach(node)
        try:
            while not self._stop.is_set():
                rclpy.spin_once(node, timeout_sec=0.1)
        finally:
            node.destroy_node()
            rclpy.shutdown()
