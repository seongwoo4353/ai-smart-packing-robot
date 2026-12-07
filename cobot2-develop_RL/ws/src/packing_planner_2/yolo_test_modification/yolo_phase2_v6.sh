#!/usr/bin/env bash
# Phase 2 강화학습 v6 (2026-12-03, v4 와 이어서 학습 · 작업대에 누운 물건 집기) / 원본 v4 (2026-12-02): 사전 학습 1 에포크 → (결과 확인) → 본 학습 400 에포크. 뒤에서 돈다.
#  - 터미널을 닫아도 계속 (setsid + nohup), 로그는 demo/runs/v6_run.log
#  - 돌아가는 동안 절전 · 대기(idle) 절전 · 덮개 닫힘 절전을 막는다 (systemd-inhibit + gnome-session-inhibit)
#  - 단계마다 DB(MongoDB) 연결 확인 → 끝나면 로컬 저장(save: 기록 · 모델 · CSV) + DB 백업(JSONL · 모델)
#  - 멈추거나(stop · 재부팅 · 오류) 다시 start 하면 멈춘 단계 · 에포크부터 이어서
#
#   bash yolo_phase2_v6.sh start     사전 학습 1 에포크를 뒤에서 돌리고 멈춤 (결과 확인용)
#   bash yolo_phase2_v6.sh main      결과를 확인한 뒤 본 학습 400 에포크 시작 (멈췄으면 이어서)
#   bash yolo_phase2_v6.sh db        DB 연결 확인 + v4~v6 기록 · 갱신 보기
#   bash yolo_phase2_v6.sh updates   로컬 DB 업데이트: 저장된 v4~v6 에포크 · 갱신 대기 · 정책 갱신 표 (watch -n 60 으로 계속 보기)
#   bash yolo_phase2_v6.sh result    v4~v6 에포크마다 결과 값 (물건별 점수 · 순서 · 무게 · 다시 집기 · 자리) + 마지막 그림 열기
#   bash yolo_phase2_v6.sh status    단계 · 배운 에포크 · 최근 결과
#   bash yolo_phase2_v6.sh log       로그 따라 보기 (Ctrl+C 는 보기만 끝냄, 학습은 계속)
#   bash yolo_phase2_v6.sh stop      멈춤 (같은 start 로 이어서)
#   bash yolo_phase2_v6.sh backup    지금 DB 를 로컬로 백업
#   bash yolo_phase2_v6.sh reset     처음(사전 학습)부터 다시 하도록 단계 표시만 지움 (기록 · DB 는 그대로)
#
# 설정 (앞에 붙임): PRE=1 MAIN=400 CV_AUTO=yolo(기본) · truth VIEW_AUTO=true(MuJoCo 창) SPEED_AUTO(사전 2 · 본 8) FOLLOW=0(로그 안 따라봄)
#   RLDB=off(기본: 로컬 DB 만) · on(MongoDB 에도)
#   LOCAL_OUT=~/cobot2_rl/ws/src/packing_planner_2/results/mujoco_rl_v5 (develop_RL 쪽 로컬 저장)
# 실제 로봇은 움직이지 않는다 (MuJoCo 시뮬). 충전기를 꽂아 두기: 배터리가 다 되면 막을 수 없음.
set -u
ROOT="$(cd "$(dirname "$0")" && pwd)"
D="$ROOT/demo/runs"
S="$ROOT/yolo_phase2_muzoko.sh"
PRE="${PRE:-1}"
MAIN="${MAIN:-400}"
STAGE="$D/v6_stage"        # new → pre → review(멈춤, 결과 확인) → main_new → main → done
PGIDF="$D/v6.pgid"
STOPF="$D/v6_stop"
LOG="$D/v6_run.log"
BK="$D/backup_v6"          # DB 전체 백업 (JSONL + 모델 바이너리)
[ -d "$HOME/cobot2_rl/ws/src/packing_planner_2" ] && _OUT_DEF="$HOME/cobot2_rl/ws/src/packing_planner_2/results/mujoco_rl_v5" || _OUT_DEF="$ROOT/results/mujoco_rl_v5"
OUT="${LOCAL_OUT:-$_OUT_DEF}"
RETRY="${RETRY:-5}"        # auto 가 오류로 끝나면 1분 쉬고 다시 (최대 횟수)
USER_RLDB="${RLDB:-off}"   # 2026-12-03: 기본 로컬 DB 만 (MongoDB 에 올리려면 RLDB=on)
[ "$USER_RLDB" = on ] && USER_RLDB=""
# 2026-12-03: 기본 YOLO 로 검출 (시뮬 정답은 CV_AUTO=truth), MuJoCo 뷰어 창 기본 켬
export RLDB="$USER_RLDB" CV_AUTO="${CV_AUTO:-yolo}" VIEW_AUTO="${VIEW_AUTO:-true}" LOCAL_OUT="$OUT"
mkdir -p "$D"

running() { [ -f "$PGIDF" ] && kill -0 -- "-$(cat "$PGIDF")" 2>/dev/null; }
say() { echo "[v6 $(date '+%m-%d %H:%M:%S')] $*"; }
learned() {
  /usr/bin/python3 - "$D/loop_log.jsonl" <<'PY'
import json, os, sys
f = sys.argv[1]
rows = [json.loads(x) for x in open(f) if x.strip()] if os.path.isfile(f) else []
print(sum(bool(r.get("learned")) for r in rows), sum(bool(r.get("learned")) and r.get("score_version") in ("item_v6", "item_v5", "item_v4") for r in rows))
PY
}

result() {   # v4~v6 에포크 결과 값 (loop_log) · 마지막 갱신 · 그림. $1 = 최근 몇 개 (기본 전부), $2 = open 이면 마지막 그림 열기
  /usr/bin/python3 - "$D" "${1:-0}" <<'PY'
import json, os, sys
d, last = sys.argv[1], int(sys.argv[2])
NAME = {"P001": "빼빼로", "P002": "오레오", "P003": "마이쮸", "P004": "다이제", "P005": "초코송이", "P006": "초코비", "P007": "초코픽"}
f = os.path.join(d, "loop_log.jsonl")
rows = [json.loads(x) for x in open(f) if x.strip()] if os.path.isfile(f) else []
v4 = [r for r in rows if r.get("score_version") in ("item_v6", "item_v5", "item_v4")]
show = v4[-last:] if last else v4
learned = [r for r in v4 if r.get("learned")]
print(f"== v4~v6 결과: 배운 에포크 {len(learned)} · 다 담음 {sum(bool(r.get('all_loaded')) for r in learned)}"
      + (f" · 평균 점수 {sum(r['reward'] for r in learned) / len(learned):+.1f}" if learned else ""))
for r in show:
    mark = "" if r.get("learned") else "  (안 셈)"
    print(f"\n[{r.get('time', '')[5:16]}] {r.get('combo', '')}  끝 {r.get('end')}  담김 {r.get('loaded', 0)}  점수 {r['reward'] if r.get('reward') is not None else float('nan'):+.1f}"
          f"  눕힘 {[NAME.get(p, p) for p in r.get('lying') or []] or '-'}{mark}")
    for p in r.get("parts") or []:
        pid = p.get("product_id") or ""
        what = "담김" if p.get("grasp") is None and p.get("cause") is None else f"실패({p.get('grasp') or p.get('cause')})"
        print(f"   {NAME.get(pid, pid or p.get('id', '')[-7:]):6} {what:14} 점수 {p.get('points', 0):+6.1f}  순서 {p.get('order', 0):+d}"
              f"  무게 {p.get('stack', 0):+d}  다시집기 {p.get('retries', 0)}  자리 {p.get('spot', '-')}  자리감점 {p.get('moved', 0)}"
              f"  바닥 {p.get('place', 0):+.1f}")
    if r.get("folder"):
        print(f"   그림: {r['folder']}/plan.png · final.png · compare.png")
u = [json.loads(x) for x in open(os.path.join(d, "update_log.jsonl")) if x.strip()] if os.path.isfile(os.path.join(d, "update_log.jsonl")) else []
u = [x for x in u if "warmup" in x]
if u:
    x = u[-1]
    print(f"\n== 마지막 갱신: 가치망만 {x.get('warmup')} · 최대 폭 {x.get('target_kl')} · 가치망 오차 {x.get('value_loss')} · 엔트로피 {x.get('entropy')}")
else:
    print("\n== 정책 갱신: 아직 없음 (본 학습 첫 10 에포크 뒤 첫 갱신 = 가치망만)")
if show and show[-1].get("folder"):
    print(f"LAST_FOLDER={show[-1]['folder']}")
PY
}

open_last() {   # 마지막 에포크 그림 열기 (화면이 있을 때)
  local f
  f="$(result 1 | sed -n 's/^LAST_FOLDER=//p')"
  [ -n "$f" ] && [ -n "${DISPLAY:-}${WAYLAND_DISPLAY:-}" ] || return 0
  for g in plan final compare; do [ -f "$f/$g.png" ] && xdg-open "$f/$g.png" >/dev/null 2>&1 & done
}

backup() {   # 로컬 저장 + DB 백업 (DB 가 없으면 로컬 저장만)
  say "로컬 저장 · DB 백업 ($1)"
  bash "$S" save || say "save 실패 (기록 파일은 demo/runs 에 그대로)"
  [ "$USER_RLDB" = off ] && return
  if bash "$S" db check >/dev/null 2>&1; then
    bash "$S" db sync && export RLDB=""                   # 끊긴 동안 로컬에 남긴 기록을 MongoDB 로 올림 → 다음 단계는 바로 DB 저장
  else
    say "MongoDB 아직 연결 안 됨 → 로컬 기록 유지 (연결되면 bash $0 backup 또는 다음 단계에서 올림)"
    return
  fi
  if bash "$S" db backup --version item_v6 --output "$BK"; then
    mkdir -p "$OUT/db_export" && cp "$BK/RLEpisode.jsonl" "$BK/RLUpdate.jsonl" "$OUT/db_export/"
    say "백업: $BK (전체) · $OUT/db_export (JSONL · CSV)"
  else
    say "DB 백업 실패 → 기록은 demo/runs/rl_db_pending.jsonl 에 남아 다음 연결 때 올라감 (bash $S db sync)"
  fi
}

auto_until_done() {   # $1 = 이 단계 에포크 수. 단계 목표(v6_goal_<단계>)를 채우면 0, 멈추라고 하면 1
  local n="$1" name="$2" k all v4 goal f="$D/v6_goal_$2"
  shift 2
  read -r all v4 <<< "$(learned)"
  [ -f "$f" ] || echo $((all + n)) > "$f"                 # 단계 목표 = 시작할 때 배운 에포크 + n (다시 켜도 같은 목표)
  goal="$(cat "$f")"
  for k in $(seq 1 "$RETRY"); do
    [ -f "$STOPF" ] && return 1
    read -r all v4 <<< "$(learned)"
    [ "$all" -ge "$goal" ] && return 0
    rm -f "$D/auto_goal"                                  # auto 목표도 남은 수로 맞춤
    env "$@" TOTAL=$((goal - all)) bash "$S" auto < /dev/null
    read -r all v4 <<< "$(learned)"
    [ "$all" -ge "$goal" ] && return 0
    [ -f "$STOPF" ] && return 1
    say "auto 가 목표 전에 끝남 → 1분 뒤 이어서 ($k/$RETRY)"
    sleep 60
  done
  say "auto 가 $RETRY 번 이어서 끝나 멈춤 → demo/runs/auto_loop.log · auto_server.log 확인 후 start"
  return 1
}

run() {   # 실제 순서 (start 가 절전 막기 안에서 뒤로 띄움)
  ps -o pgid= $$ | tr -d ' ' > "$PGIDF"
  trap 'rm -f "$PGIDF"' EXIT
  rm -f "$STOPF"
  say "시작: 사전 $PRE · 본 $MAIN 에포크, 인식 $CV_AUTO, 로컬 저장 $OUT"
  grep -q 1 /sys/class/power_supply/AC*/online 2>/dev/null || grep -q 1 /sys/class/power_supply/ACAD/online 2>/dev/null \
    || say "※ 충전기가 빠져 있음: 배터리가 다 되면 멈춥니다"
  if [ "$USER_RLDB" = off ]; then
    say "RLDB=off: DB 없이 로컬에만 저장"
  elif ! bash "$S" db check; then
    # 2026-12-03: MongoDB 가 안 되면 멈추지 않고 로컬에 남긴 채 학습 (rl_db_pending.jsonl). 단계가 끝날 때 다시 연결해 올림
    say "※ MongoDB 연결 안 됨 (Atlas Network Access 에 이 컴퓨터 IP 가 있는지 확인) → 로컬에 남기고 계속, 연결되면 자동으로 올림"
    export RLDB=off
  fi
  local st
  st="$(cat "$STAGE" 2>/dev/null || echo new)"
  if [ "$st" = new ]; then
    rm -f "$D/auto_goal"
    if [ -f "$D/eval_log.jsonl" ] && [ ! -f "$D/eval_log_v3.jsonl" ]; then
      mv "$D/eval_log.jsonl" "$D/eval_log_v3.jsonl"       # v3 평가는 따로 → 본 학습 시작 때 v4 기준 평가
    fi
    st=pre; echo pre > "$STAGE"
  fi
  if [ "$st" = pre ]; then
    say "1/2 사전 학습 $PRE 에포크 (평가 없음. 갱신은 본 학습 첫 묶음에 같이 들어감)"
    auto_until_done "$PRE" pre EVAL_EVERY=0 SPEED_AUTO="${SPEED_AUTO:-2.0}" || exit 1
    backup "사전 학습 끝"
    echo review > "$STAGE"
    result 0 | grep -v '^LAST_FOLDER='                    # 결과 값을 로그에
    open_last
    command -v notify-send >/dev/null && notify-send "cobot2 강화학습" "사전 학습 끝: 결과 확인 후 bash yolo_phase2_v6.sh main" 2>/dev/null
    say "사전 학습 끝 → 결과 확인: bash $0 status · bash $0 db · demo/runs/epochs/ 그림. 괜찮으면 bash $0 main"
    return 0
  fi
  if [ "$st" = review ]; then
    say "결과 확인 단계 → 본 학습은 bash $0 main"
    return 0
  fi
  if [ "$st" = main_new ]; then
    rm -f "$D/auto_goal"
    st=main; echo main > "$STAGE"
  fi
  if [ "$st" = main ]; then
    say "2/2 본 학습 $MAIN 에포크 (${EPOCHS:-10} 에포크마다 갱신, 시작 · 200 에포크마다 · 끝에 평가)"
    auto_until_done "$MAIN" main SPEED_AUTO="${SPEED_AUTO:-8.0}" || exit 1
    backup "본 학습 끝"
    echo done > "$STAGE"
    result 20 | grep -v '^LAST_FOLDER='
    command -v notify-send >/dev/null && notify-send "cobot2 강화학습" "본 학습 $MAIN 에포크 끝" 2>/dev/null
  fi
  read -r all v4 <<< "$(learned)"
  say "끝: 배운 에포크 v4~v6 $v4 (전체 $all). 결과 $OUT · 백업 $BK"
}

case "${1:-help}" in
  main)
    st="$(cat "$STAGE" 2>/dev/null || echo new)"
    case "$st" in
      review) echo main_new > "$STAGE" ;;
      main_new|main) ;;
      done) say "이미 끝남 (처음부터: bash $0 reset)"; exit 0 ;;
      *) say "사전 학습이 아직 (단계 $st) → 먼저 bash $0 start"; exit 1 ;;
    esac
    exec bash "$0" start ;;
  db)
    bash "$S" db check || exit 1
    bash "$S" db recent --version item_v6 --last "${LAST:-20}"
    bash "$S" db summary --version item_v6 ;;
  start)
    if running; then say "이미 돌고 있음 (bash $0 status · log)"; exit 0; fi
    [ "$(cat "$STAGE" 2>/dev/null)" = review ] && { say "사전 학습 끝, 결과 확인 단계 → 본 학습은 bash $0 main"; exit 0; }
    [ "$(cat "$STAGE" 2>/dev/null)" = done ] && { say "이미 끝남 (처음부터: bash $0 reset)"; exit 0; }
    cmd=(bash "$0" _run)
    command -v gnome-session-inhibit >/dev/null && [ -n "${DBUS_SESSION_BUS_ADDRESS:-}" ] && \
      cmd=(gnome-session-inhibit --inhibit suspend:idle --reason "cobot2 강화학습 v6" "${cmd[@]}")
    command -v systemd-inhibit >/dev/null && \
      cmd=(systemd-inhibit --what=sleep:idle:handle-lid-switch --who=cobot2-rl --why="강화학습 v6 (MuJoCo)" --mode=block "${cmd[@]}")
    setsid nohup "${cmd[@]}" >> "$LOG" 2>&1 < /dev/null &
    sleep 3
    if running; then
      say "뒤에서 시작함 (MuJoCo 창 $VIEW_AUTO). 절전 · 덮개 닫힘 막음. 결과: bash $0 result · 진행: bash $0 status · 멈춤: bash $0 stop"
      if [ "${FOLLOW:-1}" != 0 ]; then
        say "로그를 따라 봅니다 (Ctrl+C 는 보기만 끝냄, 학습은 계속)"
        tail -n 5 -f "$LOG"
      fi
    else
      say "시작하지 못함 → tail -30 $LOG"; tail -30 "$LOG"; exit 1
    fi ;;
  _run) run ;;
  stop)
    touch "$STOPF"
    if running; then
      kill -INT -- "-$(cat "$PGIDF")"
      for _ in $(seq 30); do running || break; sleep 1; done
      running && kill -TERM -- "-$(cat "$PGIDF")"
      say "멈춤 (같은 start 로 이어서)"
    else
      say "돌고 있지 않음"
    fi ;;
  status)
    read -r all v4 <<< "$(learned)"
    echo "단계: $(cat "$STAGE" 2>/dev/null || echo new) · $(running && echo 도는 중 || echo 멈춤) · 배운 에포크 v4~v6 $v4 (전체 $all) · 목표 사전 $PRE + 본 $MAIN"
    systemd-inhibit --list 2>/dev/null | grep -q cobot2-rl && echo "절전 막기: 켜짐" || echo "절전 막기: 꺼짐 (돌고 있지 않으면 정상)"
    /usr/bin/python3 "$ROOT/demo/test/status.py" --last 8 ;;
  log) tail -n 40 -f "$LOG" ;;
  backup) backup "직접" ;;
  updates)
    /usr/bin/python3 - "$D" <<'PY'
import json, os, sys, time
d = sys.argv[1]
def rows(name):
    f = os.path.join(d, name)
    return [json.loads(x) for x in open(f) if x.strip()] if os.path.isfile(f) else []
eps = []
for n in sorted(os.listdir(os.path.join(d, "episodes"))) if os.path.isdir(os.path.join(d, "episodes")) else []:
    if n.endswith(".json"):
        j = json.load(open(os.path.join(d, "episodes", n)))
        if j.get("score_version") in ("item_v6", "item_v5", "item_v4") and not j.get("greedy"):
            eps.append(j)
q = rows("rl_db_pending.jsonl")
loop = [r for r in rows("loop_log.jsonl") if r.get("score_version") in ("item_v6", "item_v5", "item_v4")]
print(f"== 로컬 DB ({time.strftime('%m-%d %H:%M:%S')})")
print(f"   v4~v6 에포크 기록 {len(eps)}개 (demo/runs/episodes) · 갱신에 씀 {sum(bool(e.get('used')) for e in eps)} · 갱신 대기 {sum(not e.get('used') for e in eps)}")
print(f"   그중 v6 {sum(e.get('score_version') == 'item_v6' for e in eps)}개 · v5 {sum(e.get('score_version') == 'item_v5' for e in eps)}개 · v4 {sum(e.get('score_version') == 'item_v4' for e in eps)}개")
print(f"   MongoDB 로 올릴 대기열 {len(q)}개 (에포크 {sum(x.get('kind') == 'episode' for x in q)} · 갱신 {sum(x.get('kind') == 'update' for x in q)}) — RLDB=off 면 로컬에만")
if loop:
    ok = [r for r in loop if r.get("learned")]
    last = loop[-1]
    print(f"   배운 에포크 {len(ok)} · 다 담음 {sum(bool(r.get('all_loaded')) for r in ok)} · 평균 점수 "
          f"{(sum(r['reward'] for r in ok) / len(ok)) if ok else 0:+.1f} · 마지막 {last.get('time', '')[5:16]} {last.get('combo', '')} → {last.get('end')} {last.get('reward')}")
ups = [u for u in rows("update_log.jsonl") if "warmup" in u]
print(f"\n== 정책 갱신 {len(ups)}번 (최근 10)")
print(f"   {'시각':11} {'에포크':>5} {'가치망만':>6} {'최대폭':>6} {'가치망오차':>9} {'엔트로피 전→후':>15} {'외부실패':>7} {'놓기점수':>7} {'평균점수':>7} {'지난기록':>6} {'같이씀':>5} {'②몫':>4} {'조합기준':>6}")
for u in ups[-10:]:
    e = u.get("entropy") or [0, 0]
    print(f"   {u.get('time', '')[5:16]:11} {u.get('episodes', 0):>5} {('예' if u.get('warmup') else '-'):>6} {u.get('target_kl', '-'):>6} "
          f"{u.get('value_loss', 0):>9.2f} {e[0]:>7.3f}→{e[1]:<7.3f} {u.get('external_fail_rate', 0):>7.2f} {u.get('place_points', 0):>7.2f} {u.get('mean_return', 0):>7.2f} {u.get('past', 0):>6} {u.get('replayed', '-'):>5} {u.get('replay_weight', '-'):>4} {u.get('combo_baseline', '-'):>6}")
auto = [u["replay_auto"] for u in ups if str(u.get("replay_auto", "")).startswith("②")]
print(f"   ② 자동 조절: {auto[-1] if auto else '바뀐 적 없음'}" + ("" if not ups or "replay_auto" not in ups[-1] else f" (지금 {ups[-1].get('replay_auto')}, 몫 {ups[-1].get('replay_weight')})"))
PY
    ;;
  result) result "${LAST:-0}" | grep -v '^LAST_FOLDER='; [ "${OPEN:-1}" != 0 ] && open_last ;;
  reset)
    running && { say "돌고 있음 → 먼저 stop"; exit 1; }
    rm -f "$STAGE" "$D/auto_goal" "$STOPF" "$D"/v6_goal_*; say "단계 표시를 지움 (다음 start 는 사전 학습부터)" ;;
  *) sed -n '2,23p' "$0" ;;
esac
