"""PPO 갱신 시험: 정책 · 가치망 나누기, 가치망 초기화, 여러 번 모아 갱신 (2026-12-01). 로봇 · ROS 없이."""
import pytest

torch = pytest.importorskip("torch")

from packing_planner.phase2_ppo import (INPUTS, TwoPolicy, episode_returns, load_state, policy_parameters,  # noqa: E402
                                        reset_critic, update, value_parameters)


def rows(n=4, m=2, seed=0):
    g = torch.Generator().manual_seed(seed)
    return [torch.rand(n, INPUTS, generator=g) for _ in range(m)]


def step(policy, choice, reward, r=None):
    r = r or rows()
    i, j = torch.tensor(0), torch.tensor(choice)
    with torch.no_grad():
        a, b, _, v = policy.distributions(r, selected=i)
        return [r, i, j, a.log_prob(i)+b.log_prob(j), v, reward]


def prob(policy, choice):
    with torch.no_grad():
        a, b, _, _ = policy.distributions(rows(), selected=torch.tensor(0))
        return float((a.log_prob(torch.tensor(0))+b.log_prob(torch.tensor(choice))).exp())


def test_policy_and_critic_share_no_parameters():
    p = TwoPolicy()
    a, c = {id(x) for x in policy_parameters(p)}, {id(x) for x in value_parameters(p)}
    assert not a & c and len(a)+len(c) == len(list(p.parameters()))
    p.distributions(rows(), selected=torch.tensor(0))[3].backward()
    assert all(x.grad is None for x in policy_parameters(p))


def test_large_value_error_does_not_shrink_policy_step():
    """가치망이 크게 틀려도 정책은 똑같이 움직인다 (이전: 기울기를 함께 잘라 정책 신호가 약 0.5%)."""
    moved = []
    for wrong in (0., -1000.):
        torch.manual_seed(1)
        p = TwoPolicy()
        eps = [[step(p, 0, 10.)], [step(p, 1, -5.)]]
        before = [x.detach().clone() for x in policy_parameters(p)]
        reset_critic(p, wrong)
        update(p, torch.optim.SGD(p.parameters(), lr=.01), eps, recompute=True, min_std=1.)
        moved.append([x.detach()-y for x, y in zip(policy_parameters(p), before)])
    assert all(torch.allclose(a, b, atol=1e-4) for a, b in zip(*moved))


def test_old_checkpoint_starts_with_new_critic():
    old = {k: v for k, v in TwoPolicy().state_dict().items() if not k.startswith("critic_encoder")}
    old["critic.bias"] = torch.tensor([-5.5])
    p = TwoPolicy()
    assert load_state(p, old) is False and float(p.critic.bias.detach()) == 0.
    assert all(torch.equal(p.state_dict()[k], v) for k, v in old.items() if not k.startswith("critic"))
    q = TwoPolicy()
    assert load_state(q, p.state_dict()) is True
    with pytest.raises(ValueError):
        load_state(TwoPolicy(), {"encoder.0.weight": old["encoder.0.weight"]})


def test_reset_critic_predicts_given_score():
    p = TwoPolicy()
    reset_critic(p, 8.65)                                                   # 물건 1개당 값 (2026-12-02): 남은 물건 수를 곱해 돌려줌
    r = rows(seed=3)
    assert float(p.distributions(r, selected=torch.tensor(1))[3].detach()) == pytest.approx(8.65*len(r))


def test_batch_rewards_success_and_punishes_failure():
    """가치망이 −5 로 잘못 예상하던 기록이라도, 모아서 갱신하면 실패한 선택의 확률이 내려간다."""
    torch.manual_seed(2)
    p = TwoPolicy()
    eps = []
    for choice, reward in [(0, 13.7)]*7+[(1, -1.3)]*3:
        s = step(p, choice, reward)
        s[4] = torch.tensor(-5.5)
        eps.append([s])
    ok, bad = prob(p, 0), prob(p, 1)
    reset_critic(p, sum(episode_returns(e)[0] for e in eps)/len(eps))
    update(p, torch.optim.Adam(p.parameters(), lr=3e-3), eps, recompute=True, min_std=1., critic_epochs=5)
    assert prob(p, 0) > ok and prob(p, 1) < bad


def test_equal_results_do_not_move_policy_much():
    torch.manual_seed(4)
    p = TwoPolicy()
    eps = [[step(p, k % 2, 13.7+.01*k)] for k in range(10)]
    reset_critic(p, 13.7)
    before = prob(p, 0)
    update(p, torch.optim.SGD(p.parameters(), lr=.01), eps, recompute=True, min_std=1.)
    assert prob(p, 0) == pytest.approx(before, abs=1e-3)


def test_candidate_positions_are_floats():
    """정수 좌표는 ROS Point 메시지에 못 넣어 planner 가 강제 종료된다."""
    from packing_planner.bin_packing import Box, GripperSpec, Item, PackingConfig
    from packing_planner.phase2 import PackingEnv
    env = PackingEnv([Item("a", "P002", (60., 50., 40.), 200.)], Box("B", (200., 150., 100.)),
                     GripperSpec(), PackingConfig())
    found = [p for group in env.choices() for p in group]
    assert found and all(type(x) is float for p in found for x in p.pos_mm)


def test_checkpoint_with_20_inputs_keeps_the_same_policy():
    """이전 모델은 새 입력 가중치가 0 이라 고르는 확률이 그대로다."""
    p = TwoPolicy()
    old = dict(p.state_dict())
    for key in ("encoder.0.weight", "critic_encoder.0.weight"):
        old[key] = old[key][:, :20]
    q = TwoPolicy()
    assert load_state(q, old) is False
    r, changed = rows(), [x.clone() for x in rows()]
    for x in changed:
        x[:, 20:] += 5.
    with torch.no_grad():
        a = q.distributions(r, selected=torch.tensor(0))[1].logits
        assert torch.allclose(a, q.distributions(changed, selected=torch.tensor(0))[1].logits)


def box_env(n=2):
    from packing_planner.bin_packing import Box, GripperSpec, Item, PackingConfig
    from packing_planner.phase2 import PackingEnv
    env = PackingEnv([Item(str(k), "P", (60., 50., 40.), weight_g=100.) for k in range(n)], Box("B", (260., 170., 100.)),
                     GripperSpec(), PackingConfig(tolerance_mm=0))
    env.objective, env.floor_first = "floor_j4", True
    return env


def test_observation_sees_distance_and_floor_gain():
    from packing_planner.phase2_ppo import observation
    env = box_env()
    assert float(observation(env, env.choices())[0][:, 20].max()) == 0.       # 아직 놓인 물건 없음
    env.step(env.choices()[0][0])
    groups = env.choices()
    row = observation(env, groups)[0]
    far = [abs(p.pos_mm[0]-env.placed[0].pos_mm[0])+abs(p.pos_mm[1]-env.placed[0].pos_mm[1]) for p in groups[0]]
    near, away = far.index(min(far)), far.index(max(far))
    assert row.shape[1] == INPUTS and row[near, 20] < row[away, 20]
    assert float(row[0, 22]) == pytest.approx(0.5, abs=.01)                   # 두 물건 중 하나의 바닥


def packed(env, pick=0):
    while env.remaining:
        env.step(env.choices()[0][pick])
    return list(env.placed)


def moved(placed, dx):
    from dataclasses import replace
    last = placed[-1]
    return [*placed[:-1], replace(last, pos_mm=(last.pos_mm[0]+dx, *last.pos_mm[1:]))]


def test_improvement_puts_floor_first():
    """바닥을 덜 채우면 J4 · 중심이 아무리 좋아도 낮다. 바닥이 같으면 가깝고 작은 쪽이 높다."""
    from dataclasses import replace
    from packing_planner.phase2 import improvement
    env = box_env()
    base = moved(packed(env), 60)
    near, far = env.placed, moved(base, 20)
    stacked = [base[0], replace(base[1], pos_mm=(*base[0].pos_mm[:2], base[0].top))]
    assert improvement(base, base, env.box) == 0.
    assert improvement(near, base, env.box) > 0. > improvement(far, base, env.box) >= -.8
    assert improvement(stacked, base, env.box) < -1. < improvement(far, base, env.box)
    assert improvement(base, stacked, env.box) > 0.                           # 바닥을 더 채움
    assert improvement(near, base, env.box, "j1234") > 0.                     # 이전 가중합 목적함수도 됨


def test_improvement_reward_comes_once_at_the_end():
    from packing_planner import phase2_reward as points
    from packing_planner.phase2 import improvement
    base = moved(packed(box_env()), 60)
    totals = []
    for b in (None, base):
        env = box_env()
        env.baseline = b
        placed = packed(env)
        totals.append(env.total_reward)
    assert totals[1]-totals[0] == pytest.approx(improvement(placed, base, env.box)*points.OBJECTIVE/points.SCALE)


def test_unloaded_order_is_never_positive():
    """다 못 담은 주문은 어떤 선택도 + 를 받지 않는다."""
    from packing_planner.bin_packing import Box
    from packing_planner.phase2_ppo import rollout
    torch.manual_seed(0)
    env = box_env(3)
    env.box = Box("B", (120., 110., 45.))                                    # 하나만 들어감
    history = rollout(env, TwoPolicy(), unloaded_penalty=1., max_invalid=3)
    assert env.remaining and env.invalid_actions <= 3 and history
    assert all(s[5] <= 0 for s in history) and env.total_reward < 0
    assert len(env.trace) == len(history)


def test_big_item_first_is_rewarded():
    from packing_planner.bin_packing import Box, GripperSpec, Item, PackingConfig
    from packing_planner.phase2 import PackingEnv
    items = [Item("big", "P", (80., 60., 40.), weight_g=100.), Item("small", "P", (40., 40., 30.), weight_g=100.)]
    first = {}
    for name in ("big", "small"):
        env = PackingEnv(items, Box("B", (260., 170., 100.)), GripperSpec(), PackingConfig(tolerance_mm=0))
        env.objective, env.floor_first = "floor_j4", True
        p = next(g[0] for g in env.choices() if g[0].item.instance_id == name)
        env.step(p)
        first[name] = env.last_row["order"]
    assert first == {"big": 1, "small": -1}


def test_points_failure_is_below_every_success():
    from itertools import product as every
    from packing_planner.phase2_reward import epoch_points, item_points
    good = [item_points(o, p, f, {"loaded": True, "flat": x, "stuck_s": s})
            for o, p, f, x, s in every((1, -1), (-9, 0, 9), (-9, 0, 9), (True, False, None), (0, 30))]
    bad = [item_points(o, 9., 9., {"loaded": l, "grasp": g, "unseen": u, "stopped": st, "forced": fo})
           for o, (l, g), u, st, fo in every((1, -1), ((False, None), (False, "missed"), (False, "dropped"), (True, "crushed")),
                                             (0, 1), (False, True), (False, True))]
    assert max(bad) <= -5 < 0 <= min(good)
    assert item_points(1, 0, 0, {"loaded": False, "grasp": "missed"}) == -15
    assert item_points(1, 0, 0, {"loaded": False, "grasp": "dropped"}) == -10
    assert epoch_points([17., -10.]) == 7 and epoch_points([15., 12.]) == 27       # 2026-12-02: 성공 + 벌점 합 (건너뛰기)


def test_points_v3_team_rules():
    """팀 기준: 순서 ±5 · 평평 ±5 · 바닥 30 mm 1칸 +1 · 걸림 -1/초 · 집기 -15/-10/-5. 성공은 잘리지 않고 구분된다."""
    from packing_planner import phase2_reward as points
    from packing_planner.phase2_reward import cause, floor_points, item_points, placement_points
    assert floor_points(36) == 1.0 and floor_points(-36) == -1.0                      # 5 mm 칸 36개 = 30 mm 1칸
    ok = {"loaded": True, "flat": True}
    assert item_points(1, 0, 0, ok) - item_points(-1, 0, 0, ok) == 2 * points.ORDER == 10
    assert item_points(1, 0, 0, ok) - item_points(1, 0, 0, {**ok, "flat": False}) == 2 * points.FLAT == 10
    assert item_points(1, 0, 0, ok) - item_points(1, 0, 0, {**ok, "stuck_s": 3}) == 3
    worst = {"loaded": True, "flat": False}
    assert item_points(-1, 2., 0, worst) == 2. > item_points(-1, 0., 0, worst) == 0.   # 순서 · 평평 둘 다 틀려도 자리 차이가 남음
    assert placement_points(36 * 4, 0.) - placement_points(36 * 4, .5) == pytest.approx(1.)   # J4 는 작은 값
    assert cause({"loaded": True}) is None
    assert cause({"loaded": False, "grasp": "missed"}) == cause({"loaded": False, "stopped": True}) == "external"
    assert cause({"loaded": False}) == cause({"loaded": False, "unseen": 1}) == "policy"
    assert cause({"loaded": False, "cause": "external"}) == "external"


def test_external_weight_between_cut_and_plain_ppo():
    """w = 1 은 일반 PPO 와 같고, w = 0 은 그 선택을 배우지 않는다. 외부 원인 가중치 규칙."""
    from packing_planner.phase2_reward import learn_weight
    assert learn_weight({"loaded": True}) == 1.0 and learn_weight({"loaded": False}) == 1.0           # 성공 · 정책 탓
    assert learn_weight({"loaded": False, "grasp": "missed"}) == 0.5                              # 실물: 고장 정보 없음
    assert learn_weight({"loaded": False, "cause": "external", "grasp": "dropped", "faults": []}) == 1.0   # 시뮬: 주입 고장 없는 놓침
    assert learn_weight({"loaded": False, "grasp": "dropped", "faults": ["slip"]}) == 0.3
    assert learn_weight({"loaded": False, "cause": "external", "faults": ["abort"]}) == 0.0
    assert learn_weight({"loaded": False, "stopped": True}) == 0.0
    torch.manual_seed(0)
    a, b = TwoPolicy(), TwoPolicy()
    b.load_state_dict(a.state_dict())
    eps_a, eps_b = [[step(a, 0, 1.), step(a, 1, -3.)]], [[step(b, 0, 1.), step(b, 1, -3.)]]
    for p, e, kw in ((a, eps_a, {}), (b, eps_b, {"weight": [1.0]})):
        torch.manual_seed(1)
        update(p, torch.optim.Adam(policy_parameters(p), lr=.003), e, recompute=True, min_std=1., entropy_weight=0., **kw)
    assert all(torch.equal(x, y) for x, y in zip(a.state_dict().values(), b.state_dict().values()))


def test_order_only_choice_trains_item_head_not_place_head():
    """상자에 가기 전 외부 원인 실패: 순서(actor_a)만 배우고 자리(actor_b)는 그대로 (2026-12-02)."""
    torch.manual_seed(0)
    p = TwoPolicy()
    b_before = [x.clone() for x in p.actor_b.parameters()]
    a_before = [x.clone() for x in p.actor_a.parameters()]
    eps = [[step(p, 0, 1.), step(p, 1, -3.)], [step(p, 1, 2.), step(p, 0, -1.)]]
    olds = []
    for e in eps:
        with torch.no_grad():
            olds.append([float(p.distributions(s[0], selected=s[1])[0].log_prob(s[1])) for s in e])
    update(p, torch.optim.Adam(policy_parameters(p), lr=.01), [[e[-1]] for e in eps], recompute=True, min_std=1.,
           entropy_weight=0., order_only=[True, True], logp_a=[[o[-1]] for o in olds])
    assert all(torch.equal(x, y) for x, y in zip(b_before, p.actor_b.parameters()))
    assert any(not torch.equal(x, y) for x, y in zip(a_before, p.actor_a.parameters()))


def test_rollout_records_item_logp():
    from packing_planner.phase2_ppo import rollout
    torch.manual_seed(0)
    env = box_env(2)
    rollout(env, TwoPolicy())
    assert env.trace and all(isinstance(t.get("logp_a"), float) for t in env.trace)


def test_foot_penalty_counts_floor_area_difference():
    """CV 바닥 면적 vs 계획: 30 mm 칸 1칸(5 mm 칸 36개)까지는 잡음, 그 위로 1칸당 -1, 최대 -5 (2026-12-02)."""
    from packing_planner.phase2_reward import foot_penalty
    assert foot_penalty(None, 100) == 0 and foot_penalty(100, None) == 0
    assert foot_penalty(136, 100) == 0                                             # 1칸 차이 = 잡음
    assert foot_penalty(172, 100) == 1.0 and foot_penalty(100 + 36 * 20, 100) == 5.0


def test_middle_external_failure_scales_only_its_penalty():
    """건너뛰기로 중간 선택이 외부 원인 실패: 그 벌점만 w 배, 순서만 배움 (2026-12-02)."""
    torch.manual_seed(0)
    p = TwoPolicy()
    b_before = [x.clone() for x in p.actor_b.parameters()]
    e = [step(p, 0, -3.), step(p, 1, 2.)]
    with torch.no_grad():
        olds = [float(p.distributions(s[0], selected=s[1])[0].log_prob(s[1])) for s in e]
    update(p, torch.optim.Adam(policy_parameters(p), lr=.01), [e, [step(p, 1, 1.)]], recompute=True, min_std=1., entropy_weight=0.,
           weight=[[0.3, 1.0], [1.0]], order_only=[[True, False], [False]], logp_a=[olds, None])
    assert any(not torch.equal(x, y) for x, y in zip(b_before, p.actor_b.parameters()))   # 성공한 선택은 자리도 배움


def test_external_cut_does_not_push_blame_back():
    """마지막 선택이 외부 원인 실패면 그 벌점이 앞 선택에 전해지지 않는다."""
    torch.manual_seed(0)
    p = TwoPolicy()
    before = prob(p, 0)
    eps = [[step(p, 0, 1.), step(p, 1, -3.)]]
    update(p, torch.optim.Adam(policy_parameters(p), lr=.003), eps, recompute=True, min_std=1., failed=[[False, False]],
           entropy_weight=0., cut=[True])
    assert prob(p, 0) >= before - 1e-6


def test_failed_choice_goes_down_even_if_everything_failed():
    """모두 실패해도 평균을 뺀 뒤 절반이 올라가지 않는다 (가장 덜 나쁜 실패도 내려간다)."""
    torch.manual_seed(0)
    p = TwoPolicy()
    eps = [[step(p, 0, -1.)], [step(p, 1, -3.)]]
    before = [prob(p, 0), prob(p, 1)]
    update(p, torch.optim.Adam(policy_parameters(p), lr=.003), eps, recompute=True, min_std=1., failed=[[True], [True]],
           entropy_weight=0.)
    assert prob(p, 0) < before[0] and prob(p, 1) < before[1]


def test_candidates_are_spread_over_the_box():
    from packing_planner.phase2 import spread
    rows = [(x, y) for x in range(0, 200, 5) for y in range(0, 100, 5)]
    out = spread(rows, 32)
    assert len(out) == len(set(out)) == len(rows) and out[:16] == rows[:16]
    assert {x//50 for x, _ in out[16:32]} == {0, 1, 2, 3}


def test_training_uses_the_real_settings():
    import yaml
    from packing_planner.phase2_setup import real_setup
    s = real_setup()
    p = next(iter(yaml.safe_load(open(s.path)).values()))["ros__parameters"]
    assert s.grip.finger_clearance_mm == p["gripper"]["finger_clearance_mm"]
    assert s.config.tolerance_mm == p["packing"]["tolerance_mm"]
    assert s.motion.reach_max_mm == p["motion"]["reach_max_mm"] and set(s.poses) == {"B001", "B002", "B003"}


def test_reference_plan_covers_stack_only_orders():
    """빼빼로 + 오레오 2 는 2호에서 쌓아야만 담긴다: 기존 알고리즘은 못 풀지만 기준 배치가 있어야 한다."""
    from packing_planner.bin_packing import Item
    from packing_planner.phase2_baseline import baseline_plan, reference_plan
    from packing_planner.phase2_setup import real_setup
    s = real_setup()
    BOXES, CONFIG, GRIP = s.boxes, s.config, s.grip
    items = [Item("a", "P001", (164., 88., 25.), weight_g=45.), Item("b", "P002", (222., 52., 52.), weight_g=110.),
             Item("c", "P002", (222., 52., 52.), weight_g=110.)]
    cache = {}
    assert baseline_plan(items, BOXES[1], GRIP, CONFIG) is None
    plan = reference_plan(items, BOXES[1], GRIP, CONFIG, cache=cache)
    assert plan and len(plan) == 3 and max(p.pos_mm[2] for p in plan) > 0
    assert reference_plan(items, BOXES[1], GRIP, CONFIG, cache=cache) is plan
    assert reference_plan(items, BOXES[0], GRIP, CONFIG) is None              # 오레오가 1호보다 김


def test_stack_and_retry_penalty_v4():
    """2026-12-02 v4: 더 가벼운 물건 위에 올리면 -STACK_HEAVY, 다시 집기 1번당 -RETRY."""
    from packing_planner import phase2_reward as points
    ok = {"loaded": True, "flat": True}
    base = points.item_points(1, 10.0, 0.0, ok)
    assert base - points.item_points(1, 10.0, 0.0, ok, stack=-1) == points.STACK_HEAVY
    assert base - points.item_points(1, 10.0, 0.0, {**ok, "retries": 2}) == 2 * points.RETRY
    assert points.item_points(1, 10.0, 0.0, ok, stack=1) == base


def test_lying_prisms_become_candidates():
    """2026-12-02: 원통 · 육각기둥도 눕힌 자리가 후보에 나온다 (높이 100 상자에는 눕혀야만 들어감)."""
    from packing_planner.bin_packing import Box, GripperSpec, Item, PackingConfig
    from packing_planner.phase2 import PackingEnv
    items = [Item("d", "P004", (70., 70., 106.), shape="cylinder", allow_tipping=True),
             Item("b", "P006", (93., 77., 129.), shape="hex_prism", allow_tipping=True)]
    env = PackingEnv(items, Box("B", (340., 245., 100.)), GripperSpec(), PackingConfig(allow_tipping=True), 5)
    groups = env._choices()
    assert len(groups) == 2 and all(p.axes[2] != 2 for g in groups for p in g)


def test_loaded_order_and_moved_penalty():
    """2026-12-02: 순서 점수는 담긴 물건끼리만, 계획 자리를 벗어나면 감점 (눕힌 원통은 2배)."""
    from packing_planner import phase2_reward as points
    # 큰 물건(3)을 먼저 시도했지만 실패 → 뒤에 담긴 1 · 2 만 비교: 1 이 2 보다 먼저라 -1
    assert points.loaded_order([3., 1., 2.], [False, True, True]) == [1, -1, 1]
    # 어려운 큰 물건을 마지막으로 미뤘고 못 담음 → 순서 감점 없음
    assert points.loaded_order([2., 1., 3.], [True, True, False]) == [1, 1, 1]
    assert points.moved_penalty(None) == 0 and points.moved_penalty(0.9) == 0
    assert points.moved_penalty(0.0) == points.MOVED and points.moved_penalty(0.0, roll=True) == points.MOVED * points.ROLL_MULT


def test_replay_half_weight_and_no_forced_push():
    """2026-12-03 ②: 다시 쓰는 지난 기록은 이득을 절반만 쓰고, 실패 강제 누르기 · 바뀐 폭 계산에서 빠진다.
    새 기록이 성공(선택 0), 지난 기록이 실패 표시(선택 1)여도 지난 기록 때문에 갱신이 일찍 멈추거나 실패가 강제로 눌리지 않는다."""
    torch.manual_seed(3)
    p = TwoPolicy()
    fresh = [[step(p, 0, 13.7)] for _ in range(5)]
    old = [[step(p, 1, -1.3)] for _ in range(5)]
    for e in old:
        e[0][3] = e[0][3] - 0.2                             # 지난 정책의 확률 (조금 다름)
    ok = prob(p, 0)
    reset_critic(p, 5.0)
    out = update(p, torch.optim.Adam(p.parameters(), lr=3e-3), fresh + old, recompute=True, min_std=1., target_kl=0.05,
                 failed=[[False]]*5 + [[True]]*5, push_failed=200, replay_from=5, replay_weight=0.5)
    assert out is not None and prob(p, 0) > ok


def test_baseline_runs_with_combo_average():
    """2026-12-03 A: 조합 기준을 주면 이득 기준이 (가치망 + 조합 평균) / 2 로 바뀌어도 갱신이 돈다."""
    torch.manual_seed(4)
    p = TwoPolicy()
    eps = [[step(p, 0, 10.0)], [step(p, 1, 2.0)]]
    out = update(p, torch.optim.Adam(p.parameters(), lr=3e-3), eps, recompute=True, min_std=1., baseline=[[6.0], None])
    assert out is not None
