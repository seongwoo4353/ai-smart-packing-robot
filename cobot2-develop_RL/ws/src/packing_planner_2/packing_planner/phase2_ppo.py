"""Two conditional categorical policies and a shared CPU encoder."""
import os
from math import hypot, prod
from functools import lru_cache

import torch
from torch import nn
from torch.distributions import Categorical

from .phase2 import (EPS, MAX_CONSECUTIVE_INVALID, SHAPES, PlanTimeout, center, envelope_extents, floor_cells,
                     max_floor_cells)

FAILED_ADVANTAGE = 0.5      # 실패한 선택의 이득 상한 (음수)
FAILED_DROP = 0.01          # 갱신 뒤 실패한 선택의 확률(로그)은 적어도 이만큼 내려간다
INPUTS = 23         # 후보 하나의 입력 수. 뒤 3개 = XY 평균 거리 · J4 증가 · 바닥 칸 증가 (2026-12-01)


class TwoPolicy(nn.Module):
    def __init__(self):
        super().__init__()
        self.encoder = nn.Sequential(nn.Linear(INPUTS, 48), nn.Tanh(), nn.Linear(48, 32), nn.Tanh())
        self.actor_a = nn.Linear(64, 1)
        self.actor_b = nn.Linear(96, 1)
        # 가치망은 자기 인코더를 쓴다 (정책 인코더와 나눔, 2026-12-01)
        self.critic_encoder = nn.Sequential(nn.Linear(INPUTS, 48), nn.Tanh(), nn.Linear(48, 32), nn.Tanh())
        self.critic = nn.Linear(32, 1)

    def distributions(self, rows, selected=None, greedy=False):
        encoded = [self.encoder(group) for group in rows]
        items = torch.stack([group.mean(0) for group in encoded])
        context = items.mean(0)
        a = Categorical(logits=self.actor_a(torch.cat(
            (items, context.expand_as(items)), dim=-1)).squeeze(-1))
        if selected is None:
            selected = a.logits.argmax() if greedy else a.sample()
        options = encoded[int(selected)]
        conditioning = torch.cat((context, items[selected])).expand(len(options), -1)
        b = Categorical(logits=self.actor_b(torch.cat((options, conditioning), dim=-1)).squeeze(-1))
        # 남은 물건 수는 후보 입력(len(remaining)/10)에 이미 있어 평균으로 묶어도 안다 (2026-12-02 확인)
        state = torch.stack([self.critic_encoder(group).mean(0) for group in rows]).mean(0)
        # 가치망은 '남은 물건 1개당' 예상 점수를 배우고, 남은 물건 수(고를 수 있는 물건 묶음 수)를 곱해 돌려준다 (2026-12-02).
        # 조합이 2 ~ 4개라 남은 점수 합의 크기가 크게 달라 가치망 오차가 컸음 (2차 학습 6.7 ~ 21)
        return a, b, selected, self.critic(state).squeeze(-1)*len(rows)


def relative_features(env, p, floor_xy, j4, most):
    """놓인 물건에 견준 값: 바닥 물건들과의 XY 평균 거리, J4 증가, 바닥 칸 증가 (모두 0 ~ 1 크기)."""
    x, y, _ = center(p)
    diagonal = hypot(*env.box.inner_mm[:2])
    distance = sum(hypot(x-a, y-b) for a, b in floor_xy)/len(floor_xy)/diagonal if floor_xy else 0.
    return [distance, (prod(envelope_extents([*env.placed, p]))-j4)/env.box.volume, floor_cells([p])/most]


def observation(env, groups):
    dims = env.box.inner_mm
    floor_xy = [center(q)[:2] for q in env.placed if q.pos_mm[2] < EPS]
    j4 = prod(envelope_extents(env.placed)) if env.placed else 0.
    most = max_floor_cells([q.item for q in env.placed]+env.remaining, env.box)
    return [torch.tensor([
        [*(d/axis for d, axis in zip(p.size_mm, dims)),
         *(c/axis for c, axis in zip(center(p), dims)),
         *(axis/400. for axis in dims),
         *(float(p.item.shape == shape) for shape in SHAPES),
         p.item.weight_g/1000., p.grip_width_mm/110., p.grip_axis_box,
         float(p.yaw_in_box_deg == 90), len(env.remaining)/10.,
         len(env.placed)/10., sum(q.item.volume for q in env.placed)/env.box.volume,
         p.clearance_mm/100., *relative_features(env, p, floor_xy, j4, most)]
        for p in group], dtype=torch.float32) for group in groups]


def rollout(env, policy, greedy=False, terminal_reward=None, unloaded_penalty=0., max_invalid=None, stop_when_stuck=False):
    """stop_when_stuck: 더 놓을 자리가 없으면 되짚지 않고 거기서 멈춤 (상자에 다 안 들어가는 주문의 일부 적재, 2026-12-02).
    unloaded_penalty: 다 못 담은 주문은 어떤 선택도 + 를 받지 않고(0 이하), 마지막 선택에서 이 점수 × 못 담은 비율을 더 뺀다.
    max_invalid: 되짚기를 이만큼 하면 포기. env.trace: 선택마다 점수 내역 (kept = 되짚지 않고 남은 선택)."""
    env.trace = []
    history = []
    try:
        _rollout(env, policy, greedy, terminal_reward, max_invalid, history, stop_when_stuck)
    except PlanTimeout:
        if not unloaded_penalty:
            raise
    if env.remaining and history and unloaded_penalty:
        for transition in history:
            transition[5] = min(0., transition[5])
        history[-1][5] -= unloaded_penalty*len(env.remaining)/(len(env.remaining)+len(env.placed))
        env.total_reward = sum(transition[5] for transition in history)
    return history


def _rollout(env, policy, greedy, terminal_reward, max_invalid, history, stop_when_stuck=False):
    path = []
    tried = {}
    while env.remaining and env.invalid_streak < MAX_CONSECUTIVE_INVALID:
        if max_invalid is not None and env.invalid_actions >= max_invalid:
            return
        key = tuple(env.placed)
        rejected = tried.setdefault(key, set())
        groups = [[p for p in group if p not in rejected] for group in env.choices()]
        groups = [group for group in groups if group]
        if not groups and stop_when_stuck:
            return
        if not groups:
            penalty = env.reject()
            if path and env.invalid_streak < MAX_CONSECUTIVE_INVALID:
                env.undo()
                abandoned, row = path.pop()
                row["kept"] = False
                env.total_reward -= abandoned[-1]
                abandoned[-1] = penalty
            elif history:
                history[-1][-1] += penalty
            continue
        rows = observation(env, groups)
        with torch.no_grad():
            a, b, i, value = policy.distributions(rows, greedy=greedy)
            j = b.logits.argmax() if greedy else b.sample()
            logp = a.log_prob(i)+b.log_prob(j)
        placement = groups[int(i)][int(j)]
        rejected.add(placement)
        reward = env.step(placement)
        if not env.remaining and terminal_reward is not None:
            observed = terminal_reward(env.placed)
            reward += observed
            env.total_reward += observed
        transition = [rows, i, j, logp, value, reward]
        history.append(transition)
        env.trace.append({**env.last_row, "kept": True, "logp_a": float(a.log_prob(i))})   # 순서 선택만의 확률 (2026-12-02, 나눠 갱신용)
        path.append((transition, env.trace[-1]))


def value_parameters(policy):
    return [*policy.critic_encoder.parameters(), *policy.critic.parameters()]


def policy_parameters(policy):
    skip = {id(p) for p in value_parameters(policy)}
    return [p for p in policy.parameters() if id(p) not in skip]


CRITIC_SCALE = "per_item"   # 체크포인트에 기록. 다르면 가치망을 새로 시작


def reset_critic(policy, value=0.):
    """가치망을 새로 시작한다. 어떤 상황이든 value 를 예상하는 상태 (2026-12-01)."""
    for layer in policy.critic_encoder:
        if isinstance(layer, nn.Linear):
            layer.reset_parameters()
    nn.init.zeros_(policy.critic.weight)
    nn.init.constant_(policy.critic.bias, float(value))


def load_state(policy, state):
    """체크포인트를 읽는다. 가치망이 정책과 인코더를 같이 쓰던 이전 파일이면 가치망은 새로 시작한다.
    반환: 가치망까지 읽었는지."""
    padded = False
    state = dict(state)
    for key in ("encoder.0.weight", "critic_encoder.0.weight"):     # 입력 20개짜리 이전 파일: 새 입력은 0 에서 시작
        weight = state.get(key)
        if weight is not None and weight.shape[1] == 20:
            state[key], padded = torch.cat((weight, weight.new_zeros(len(weight), INPUTS-20)), dim=1), True
    if "critic_encoder.0.weight" in state and not padded:
        policy.load_state_dict(state)
        return True
    result = policy.load_state_dict({k: v for k, v in state.items() if not k.startswith("critic")}, strict=False)
    if result.unexpected_keys or any(not k.startswith("critic") for k in result.missing_keys):
        raise ValueError(f"체크포인트가 맞지 않음: {result}")
    reset_critic(policy)
    return False


def episode_returns(episode, gamma=0.99):
    """선택마다 실제로 얻은 점수 (할인 합)."""
    total, out = 0., []
    for step in reversed(episode):
        total = step[-1] + gamma*total
        out.append(total)
    return out[::-1]


def lower_failed(policy, optimizer, rows, steps=200):
    """실패한 선택의 확률이 모두 FAILED_DROP 만큼 내려갈 때까지, 아직 안 내려간 것만 조금씩 내린다."""
    for _ in range(steps):
        over = []
        for groups, i, j, old, *_ in rows:
            a, b, _, _ = policy.distributions(groups, selected=i)
            over.append(a.log_prob(i)+b.log_prob(j)-old+FAILED_DROP)
        over = torch.stack(over)
        if float(over.detach().max()) <= 0:
            return True
        optimizer.zero_grad()
        over.clamp_min(0.).sum().backward()
        nn.utils.clip_grad_norm_(policy_parameters(policy), .5)
        optimizer.step()
    return False


def update(policy, optimizer, episodes, epochs=4, gamma=0.99, gae=0.95, normalize=True, recompute=False,
           min_std=1e-8, critic_epochs=0, failed=None, entropy_weight=.01, target_kl=None, push_failed=0, cut=None, weight=None,
           order_only=None, logp_a=None, baseline=None, replay_from=None, replay_weight=1.0):
    """PPO 갱신. 정책과 가치망은 인코더 · 기울기 자르기가 따로다 (가치망 오차가 정책 기울기를 줄이지 않게, 2026-12-01).

    recompute: 기록된 값 대신 지금 가치망으로 예상 점수를 다시 구함 (실제 로봇 여러 번을 모아 갱신할 때).
    min_std: 정규화 때 나누는 최솟값. 모두 비슷한 결과일 때 작은 차이를 크게 부풀리지 않게.
    critic_epochs: 정책 갱신 뒤 가치망만 더 배우는 횟수.
    failed: 에포크마다 선택별 실패 여부. 실패한 선택의 이득은 -FAILED_ADVANTAGE 이하로 (평균을 빼도 확률이 오르지 않게).
    push_failed: 비슷한 성공 선택에 끌려 실패한 선택이 올라갔으면 내려갈 때까지 더 내린다 (최대 이만큼 반복).
    target_kl: 정책이 이만큼 바뀌면 그 갱신을 멈춤.
    weight: 에포크마다 마지막 선택의 학습 가중치 w (외부 원인 실패, 2026-12-02). 그 선택의 목표 = w x 점수 + (1 - w) x 예상 점수.
            w = 0 이면 배우지 않고 앞 선택은 예상 점수로 이어짐, w = 1 이면 일반 PPO. 강제로 내리는 대상(failed)은 따로 정한다.
    cut: 예전 이름. True = weight 0.
    baseline: 에포크마다 선택별 같은 조합의 지난 평균 점수(할인 합) 또는 None (2026-12-03). 있으면 이득을 구할 때 기준을
              (가치망 예상 + 조합 평균) / 2 로 → 조합 난이도 차이를 빼고 정책 선택 차이를 본다. 가치망 목표는 그대로 가치망 기준.
    replay_from: 이 번호부터의 에포크는 다시 쓰는 지난 기록 (2026-12-03 ②). 이득을 replay_weight 배로 줄이고, 실패 강제 누르기와
                 한 번에 바뀌는 폭(target_kl) 계산에서는 뺀다 (새 기록이 주도하고, 같은 실패를 여러 번 누르지 않게).
    order_only: 에포크마다 True 면 마지막 선택은 순서(actor_a)만 배운다 (2026-12-02). 물건이 상자에 가기 전에 외부 원인으로
                실패해 자리 선택(actor_b)은 실행되지 않았기 때문. logp_a: 에포크마다 선택별 기록된 순서 확률(로그). 없으면 합친 값으로.
    """
    if weight is None:
        weight = [0.0 if c else 1.0 for c in cut] if cut else [1.0]*len(episodes)
    transitions, bad, replay = [], [], []
    for number, episode in enumerate(episodes):
        is_replay = replay_from is not None and number >= replay_from
        if recompute:
            with torch.no_grad():
                values = [policy.distributions(step[0], selected=step[1])[3] for step in episode]
        else:
            values = [step[4] for step in episode]
        flags = list(failed[number]) if failed and not is_replay else [False]*len(episode)
        olds = list(logp_a[number]) if logp_a and logp_a[number] is not None else [None]*len(episode)
        ws = list(weight[number]) if isinstance(weight[number], (list, tuple)) else [1.0]*(len(episode)-1) + [float(weight[number])]
        oo = order_only[number] if order_only else False
        only_steps = list(oo) if isinstance(oo, (list, tuple)) else [False]*(len(episode)-1) + [bool(oo)]
        advantage, next_value, w = 0., 0., float(ws[-1]) if ws else 1.0
        base = list(baseline[number]) if baseline and baseline[number] is not None else [None]*len(episode)
        for k, ((rows, i, j, logp, _, reward), value) in enumerate(zip(reversed(episode), reversed(values))):
            idx = len(episode)-1-k
            critic_value = value
            if base[idx] is not None:                  # 조합 기준과 섞음 (이득 계산용)
                value = (value + float(base[idx])) / 2
            if k == 0 and w < 1:                       # 외부 원인 실패: w 만큼만 점수, 나머지는 예상 점수 (이득 = w x (점수 - 예상))
                v = critic_value.detach() if torch.is_tensor(critic_value) else critic_value
                reward = w*reward + (1-w)*v
            elif k > 0 and ws[idx] < 1:                # 중간 선택의 외부 원인 실패 (건너뛰기): 벌점만 w 만큼
                reward = ws[idx]*reward
            advantage = reward + gamma*next_value - value + gamma*gae*advantage
            if not (k == 0 and w == 0):                # w = 0 이면 그 선택은 배우지 않음 (이득 0 이라 정규화만 흐림)
                only = bool(only_steps[idx] and olds[idx] is not None)
                transitions.append((rows, i, j, logp, advantage, advantage+value, olds[len(episode)-1-k], only))
                replay.append(is_replay)
            elif flags:
                flags = flags[:-1]
            next_value = value
        bad += [bool(f) for f in reversed(flags)]
    if not transitions:
        return None
    advantages = torch.stack([entry[4] for entry in transitions])
    if normalize:
        advantages = (advantages-advantages.mean())/advantages.std(unbiased=False).clamp_min(min_std)
    if any(bad):
        advantages = torch.where(torch.tensor(bad), advantages.clamp(max=-FAILED_ADVANTAGE), advantages)
    if any(replay) and replay_weight != 1.0:
        advantages = torch.where(torch.tensor(replay), advantages*replay_weight, advantages)
    actor, critic = policy_parameters(policy), value_parameters(policy)
    for _ in range(epochs):
        losses, value_errors, drift = [], [], []
        for (rows, i, j, old_logp, _, target, old_a, only), advantage, rep in zip(transitions, advantages, replay):
            a, b, _, value = policy.distributions(rows, selected=i)
            log_ratio = a.log_prob(i)-old_a if only else a.log_prob(i)+b.log_prob(j)-old_logp
            if not rep:                                # 바뀐 폭은 새 기록으로만 잼 (지난 기록은 처음부터 조금 달라 있음)
                drift.append((log_ratio.detach().exp()-1-log_ratio.detach()))
            ratio = log_ratio.exp()
            policy_loss = -torch.minimum(ratio*advantage, ratio.clamp(.8, 1.2)*advantage)
            entropy = a.entropy() if only else a.entropy()+b.entropy()
            value_error = (value-target).square()
            value_errors.append(value_error.detach())
            losses.append(policy_loss+.5*value_error-entropy_weight*entropy)
        loss = torch.stack(losses).mean()
        if target_kl is not None and drift and float(torch.stack(drift).mean()) > target_kl:
            break
        optimizer.zero_grad()
        loss.backward()
        nn.utils.clip_grad_norm_(actor, .5)
        nn.utils.clip_grad_norm_(critic, .5)
        optimizer.step()
    if any(bad) and push_failed:
        lower_failed(policy, optimizer, [t for t, f in zip(transitions, bad) if f], push_failed)
    for _ in range(critic_epochs):
        errors = torch.stack([(policy.distributions(t[0], selected=t[1])[3]-t[5]).square() for t in transitions])
        optimizer.zero_grad()
        (.5*errors.mean()).backward()
        nn.utils.clip_grad_norm_(critic, .5)
        for p in actor:
            p.grad = None                        # 가치망만
        optimizer.step()
    return float(loss.detach()), float(torch.stack(value_errors).mean())


def load_policy(path):
    """파일이 바뀌면(루프에서 새로 배움) 다시 읽는다 (2026-12-01)."""
    st = os.stat(path)
    return _load_policy(str(path), st.st_mtime_ns, st.st_ino)


@lru_cache(maxsize=4)
def _load_policy(path, _mtime, _inode):
    torch.set_num_threads(1)
    data = torch.load(path, map_location="cpu", weights_only=True)
    model = TwoPolicy()
    load_state(model, data["model"])
    return model.eval()
