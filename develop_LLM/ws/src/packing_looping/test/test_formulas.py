"""설계 4.1 ~ 4.9 수식 ↔ 코드 대조 (손계산 예시 값). 실패하면 수식과 코드 중 하나가 틀린 것."""
import numpy as np
import pytest

from packing_looping.motion.approach import ApproachConfig, ApproachController, commit_distance
from packing_looping.llm.harness import Event, Harness, HarnessConfig, LLMDecider, estimate_tokens
from packing_looping.world.camera import Intrinsics, interp_joints, look_down, pose_at_stamp
from packing_looping.world.completion import CompletionConfig, compare_after, silhouette_iou
from packing_looping.world.displacement import AcceptConfig, accept, estimate, residual_drop
from packing_looping.world.gate import Gate, GateConfig
from packing_looping.world.render import render_depth
from packing_looping.world.residual import DepthNoise, ResidualConfig, analyze
from packing_looping.world.scene import Obj, Scene

INTR = Intrinsics(fx=160.0, fy=160.0, cx=79.5, cy=59.5, width=160, height=120)
NOISE = DepthNoise(0.08, 640.0, 50.0, 1.0)
OREO = Obj("OREO#1", (66.0, 52.0, 50.0), 0.0, 0.0)


def _noisy(scene, cam, seed=0):
    d, _ = render_depth(scene, INTR, cam)
    rng = np.random.default_rng(seed)
    return d + rng.normal(0, 1, d.shape) * NOISE.sigma(d)


# ---------------------------------------------------------------- 4.1
def test_41_interp_40_percent():
    # 관절값 t=0 → 0.1 s 사이, 영상 시각 0.04 s → 40 % 지점
    q = interp_joints(0.04, 0.0, [0, 0, 0, 0, 0, 0], 0.1, [10, 20, 0, 0, 0, -10])
    assert np.allclose(q, [4, 8, 0, 0, 0, -4])


def test_41_pose_at_stamp_uses_stamp_not_now():
    fk = lambda q: look_down(q[0], q[1], 300.0)        # 가짜 정기구학: 관절값 = TCP xy
    cam = pose_at_stamp(0.04, 0.0, [0, 0], 0.1, [100, 0], fk, np.eye(4))
    assert cam[0, 3] == pytest.approx(40.0)           # 지금(100) 이 아니라 찍은 순간(40)


# ---------------------------------------------------------------- 4.2
def test_42_render_depth_table_and_box():
    cam = look_down(0.0, 0.0, 500.0)
    d, lab = render_depth(Scene(0.0, [OREO]), INTR, cam)
    assert d[60, 80] == pytest.approx(450.0)          # 가운데 = 물건 윗면 (500 − 50)
    assert lab[60, 80] == 0
    assert d[0, 0] == pytest.approx(500.0)            # 귀퉁이 = 작업대 (깊이는 광학축 z, 비스듬해도 500)
    assert lab[0, 0] == -1


# ---------------------------------------------------------------- 4.3
@pytest.mark.parametrize("f, want", [(640.0, 1.225), (385.0, 1.374)])
def test_43_sigma_hand_calc(f, want):
    # σ(300) = 300² × 0.08 / (f × 50) + 1
    assert DepthNoise(0.08, f, 50.0, 1.0).sigma(300.0) == pytest.approx(want, abs=1e-3)


def test_43_removed_is_gone_and_hand_is_intrusion():
    cam = look_down(0.0, 0.0, 330.0)
    belief = Scene(0.0, [OREO])
    rep = analyze(_noisy(Scene(0.0, []), cam), belief, INTR, cam, NOISE, ResidualConfig())
    assert rep.objects["OREO#1"].status == "gone"     # 예상보다 멂 (r > κ)
    hand = Obj("hand", (50.0, 50.0, 100.0), 90.0, 0.0)   # 시야 안 (세로 시야 ±86 mm 라 x 쪽에)
    rep = analyze(_noisy(Scene(0.0, [OREO, hand]), cam), belief, INTR, cam, NOISE, ResidualConfig())
    assert rep.objects["OREO#1"].status == "ok"
    assert len(rep.intrusions) == 1                   # 예상보다 가까움 (r < −κ), 넓이 25 cm² > 4 cm²
    assert rep.intrusions[0].x == pytest.approx(90.0, abs=6.0)


# ---------------------------------------------------------------- 4.4
def test_44_shift_20mm_8deg_and_eta():
    cam = look_down(0.0, 0.0, 280.0)
    belief = Scene(0.0, [OREO])
    truth = Scene(0.0, [OREO.moved(16.0, 12.0, np.deg2rad(8.0))])   # 20 mm · 8°
    meas = _noisy(truth, cam)
    d = estimate(meas, belief, "OREO#1", INTR, cam, NOISE, ResidualConfig(), refine=True)
    assert np.hypot(d.dx - 16.0, d.dy - 12.0) < 2.0
    assert abs(np.rad2deg(d.dyaw) - 8.0) < 1.5
    drop = residual_drop(meas, belief, "OREO#1", d, INTR, cam, NOISE, ResidualConfig())
    assert drop > 0.5                                  # η = 0.5 넘게 잔차가 줄어야 받아들임
    assert accept(d, drop) == (True, "")


def test_44_accept_limits():
    from packing_looping.world.displacement import Displacement
    assert not accept(Displacement(True, 30.0, 0.0, 0.0), 0.9)[0]               # d_L1 25 mm 넘음
    assert not accept(Displacement(True, 0.0, 0.0, np.deg2rad(20)), 0.9)[0]     # ψ_L1 15° 넘음
    assert not accept(Displacement(True, 5.0, 0.0, 0.0), 0.3)[0]                # η 0.5 못 넘음


# ---------------------------------------------------------------- 4.5
def test_45_commit_distance_and_speed():
    assert commit_distance(110.0, 80.0, 10.0) == 40.0  # d_c = z_min − ℓ_cam + m_c
    c = ApproachController(ApproachConfig(d_commit=40.0))
    cmd = c.step([5.0, 0, 100.0], [0, 0, 0], [0, 0, -1])   # d = 100 > d_c, 옆 오차 5 mm
    assert cmd.phase == "APPROACH"
    assert cmd.v[2] == pytest.approx(-100.0)           # min(100, √(2·400·100)=283) = v_max
    assert cmd.v[0] == pytest.approx(-20.0)            # K⊥ e⊥ = 4 × (−5)
    c = ApproachController(ApproachConfig(d_commit=40.0))
    cmd = c.step([1.0, 0, 5.0], [0, 0, 0], [0, 0, -1])     # d = 5 < d_c, 옆 오차 1 mm < ε⊥
    assert cmd.phase == "COMMIT"
    assert cmd.v[0] == 0.0                             # 커밋 뒤 옆 보정 0
    assert -cmd.v[2] == pytest.approx(np.sqrt(2 * 400 * 5))   # 63.2 mm/s


def test_45_hold_when_side_error_large():
    c = ApproachController(ApproachConfig(d_commit=40.0, eps_perp=3.0))
    cmd = c.step([6.0, 0, 30.0], [0, 0, 0], [0, 0, -1])
    assert cmd.phase == "HOLD" and cmd.v[2] == 0.0


# ---------------------------------------------------------------- 4.6
def test_46_gate_hand_in_then_hold_2s():
    g = Gate(GateConfig(hold_s=2.0))
    assert g.update(0.0, human=False, contact=False, event=False).mode == "OPEN"
    assert g.update(1.0, human=True, contact=False, event=False).mode == "CLOSED"
    assert g.update(2.5, human=False, contact=False, event=False).mode == "CLOSED"   # 나간 뒤 1.5 s
    assert g.update(3.1, human=False, contact=False, event=False).mode == "OPEN"     # 2 s 지남
    assert Gate(GateConfig(enabled=False)).update(0, False, False, False).rate_hz == 10.0


# ---------------------------------------------------------------- 4.7
@pytest.mark.parametrize("shift, ok", [(6.0, True), (12.0, False)])
def test_47_completion_6mm_accept_12mm_reject(shift, ok):
    cam = look_down(0.0, 0.0, 280.0)
    planned = Scene(0.0, [OREO])
    truth = Scene(0.0, [OREO.moved(shift, 0.0)])
    r = compare_after(_noisy(truth, cam), planned, "OREO#1", INTR, cam, NOISE, ResidualConfig(),
                      CompletionConfig())
    assert r.accept is ok
    assert r.actual.x == pytest.approx(shift, abs=1.5)


def test_47_iou_and_placement_hook():
    a = np.zeros((10, 10)); a[2:6, 2:6] = 50
    b = np.zeros((10, 10)); b[3:7, 2:6] = 50
    assert silhouette_iou(a, b, np.ones_like(a, bool), 5.0) == pytest.approx(12 / 20)
    cam = look_down(0.0, 0.0, 280.0)
    r = compare_after(_noisy(Scene(0.0, [OREO]), cam), Scene(0.0, [OREO]), "OREO#1", INTR, cam, NOISE,
                      ResidualConfig(), check_placement=lambda o: False)
    assert not r.accept and "배치 검사" in r.reason


# ---------------------------------------------------------------- 4.9
def test_49_budget_and_prompt_limit():
    calls = []
    dec = LLMDecider(lambda p: calls.append(p) or '{"action":"skip_item","reason":"x"}')
    h = Harness(dec, HarnessConfig(max_llm_calls=6))
    acts = [h.handle(Event("TARGET_GONE", "A", attempt=2)).by for _ in range(7)]
    assert acts == ["llm"] * 6 + ["fallback"]          # 7번째는 예산 초과
    h = Harness(dec, HarnessConfig(max_prompt_tokens=50))
    d = h.handle(Event("TARGET_GONE", "A", attempt=2, data={"x": "가" * 200}))
    assert d.by == "fallback" and "입력 예산" in d.reason
    assert estimate_tokens("abc" * 10) == 10
