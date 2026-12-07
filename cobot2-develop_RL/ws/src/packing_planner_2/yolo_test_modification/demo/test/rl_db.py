#!/usr/bin/env python3
"""강화학습 기록을 팀 MongoDB(AI_Smart_Packing_Robot)에 저장하고 다음 학습에 꺼내 쓴다 (2026-12-01). torch · ROS 없이 동작.

  rl_db.py check                 연결만 확인 (쓰지 않음)
  rl_db.py summary               조합별 성공 · 평균 점수, 갱신 기록
  rl_db.py sync                  접속이 안 될 때 남겨 둔 기록을 올림
  rl_db.py export --output 폴더   CSV 로 (엑셀)
  rl_db.py models                저장된 모델 목록,  rl_db.py model --id 번호 --output 파일.pt  모델 꺼내기

쓰는 컬렉션: RLEpisode (에포크 1개 = 문서 1개, 고른 자리 · 점수 · 입력값 포함), RLUpdate (갱신 1번 = 문서 1개, 모델 포함).
기존 컬렉션(Box · Order · PackingResult · PerceptionResult · Product · ProductInstance)은 읽지도 쓰지도 않는다.
접속 정보: 환경 변수 MONGO_URI → 이 폴더 db/.env → ~/cobot2/db/.env (화면 · 기록에 남기지 않음).
"""
import argparse
import csv
import datetime as dt
import hashlib
import json
import os
import socket
import sys
import zlib
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
RUNS = ROOT / "demo/runs"
DB_NAME = "AI_Smart_Packing_Robot"
EPISODE, UPDATE = "RLEpisode", "RLUpdate"
PENDING = "rl_db_pending.jsonl"
INPUTS = 23                      # 정책 입력 수 (phase2_ppo.INPUTS). 다르면 다시 쓰지 않는다
PAST = 40                        # 다음 학습에 꺼내 쓰는 지난 에포크 수


def find_uri():
    if os.environ.get("MONGO_URI", "").strip():
        return os.environ["MONGO_URI"].strip()
    for f in (ROOT / "db/.env", Path.home() / "cobot2/db/.env"):
        if f.is_file():
            for line in f.read_text(encoding="utf-8").splitlines():
                if line.strip().startswith("MONGO_URI="):
                    return line.split("=", 1)[1].strip().strip("\"'")
    return ""


def connect(timeout_ms=15000, tries=3):
    """DB 또는 None (접속 정보 없음 · 접속 실패 · pymongo 없음 — 이유만 알리고 학습은 계속).
    첫 연결(Atlas 주소 찾기)이 가끔 5초를 넘겨 실패해서 15초씩 3번까지 다시 해 본다 (2026-12-02)."""
    uri = find_uri()
    if not uri:
        print("  [DB] 접속 정보(MONGO_URI) 없음 → 이 컴퓨터에만 저장")
        return None
    try:
        from pymongo import MongoClient
    except ImportError as e:
        print(f"  [DB] pymongo 없음({e}) → 이 컴퓨터에 남김")
        return None
    import time
    for k in range(tries):
        try:
            client = MongoClient(uri, serverSelectionTimeoutMS=timeout_ms)
            client.admin.command("ping")
            return client[DB_NAME]
        except Exception as e:
            if k + 1 < tries:
                print(f"  [DB] 접속 실패({type(e).__name__}) → {k + 2}번째 시도", flush=True)
                time.sleep(3)
            else:
                print(f"  [DB] 접속 실패({type(e).__name__}) → 이 컴퓨터에 남기고 나중에 올립니다 (rl_db.py sync)")
    return None


def sha(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()[:12]


def now():
    return dt.datetime.now().isoformat(timespec="seconds")


def episode_id(path):
    """파일 내용으로 정하므로 같은 에포크를 두 번 올려도 문서는 하나."""
    return f"{Path(path).stem}-{sha(path)}"


def episode_doc(rec, path, source):
    """루프 기록 + 선택 파일 → 문서."""
    keys = ("epoch", "time", "combo", "order_id", "box", "end", "loaded", "detected", "scene", "grasp", "grip_log", "photo", "positions",
            "points", "failed", "parts", "all_loaded", "model", "code", "objective", "score_version", "cv", "truth", "cv_matches_truth", "tipped", "left", "voice", "settings", "combo_index",
            "sim_seed", "seconds", "loop", "method", "grasp_guess", "stuck_sensor_s")
    return {"_id": episode_id(path), "source": source, "mode": f"eval:{rec['eval']}" if rec.get("eval") else "train", "host": socket.gethostname(),
            "saved_at": now(), "score": rec.get("reward"), "used": False, "inputs": INPUTS, "file": Path(path).name,
            **{k: rec[k] for k in keys if k in rec}, "steps": zlib.compress(Path(path).read_bytes(), 9),
            "result": json.loads(Path(path).with_suffix(".json").read_text())}


def _put(db, name, doc):
    db[name].replace_one({"_id": doc["_id"]}, doc, upsert=True)


def _later(folder, row):
    folder = Path(folder)
    folder.mkdir(parents=True, exist_ok=True)
    with (folder / PENDING).open("a", encoding="utf-8") as f:
        f.write(json.dumps(row, ensure_ascii=False) + "\n")


def save_episode(db, rec, path, source, folder=RUNS):
    try:
        if db is None:
            raise ConnectionError
        _put(db, EPISODE, episode_doc(rec, path, source))
        return True
    except Exception as e:
        if db is not None:
            print(f"  [DB] 저장 실패({type(e).__name__}) → 나중에 올립니다")
        _later(folder, {"kind": "episode", "rec": rec, "path": str(path), "source": source})
        return False


def save_update(db, stats, episodes, checkpoint, before, source, folder=RUNS):
    """갱신 기록과 그때 모델. 쓴 에포크에는 used 표시."""
    ids = [episode_id(p) for p in episodes]
    doc = {"_id": f"{now()}-{sha(checkpoint)}", "time": now(), "source": source, "host": socket.gethostname(), "stats": stats, "episodes": ids,
           "model_before": before, "model_after": sha(checkpoint), "checkpoint": zlib.compress(Path(checkpoint).read_bytes(), 9)}
    try:
        if db is None:
            raise ConnectionError
        _put(db, UPDATE, doc)
        db[EPISODE].update_many({"_id": {"$in": ids}}, {"$set": {"used": True, "update": doc["_id"]}})
        return True
    except Exception:
        keep = Path(folder) / "db_pending_models" / f"{doc['model_after']}.pt"
        keep.parent.mkdir(parents=True, exist_ok=True)
        keep.write_bytes(Path(checkpoint).read_bytes())
        _later(folder, {"kind": "update", "stats": stats, "episodes": [str(p) for p in episodes], "checkpoint": str(keep), "before": before,
                        "source": source})
        return False


def sync(db, folder=RUNS):
    """남겨 둔 기록을 올린다. 반환: (올린 수, 남은 수)."""
    f = Path(folder) / PENDING
    if db is None or not f.is_file():
        return 0, sum(1 for _ in f.open()) if f.is_file() else 0
    rows = [json.loads(x) for x in f.read_text(encoding="utf-8").splitlines() if x.strip()]
    f.unlink()
    done = 0
    for r in rows:
        if r["kind"] == "episode":
            done += save_episode(db, r["rec"], r["path"], r["source"], folder)
        else:
            done += save_update(db, r["stats"], r["episodes"], r["checkpoint"], r["before"], r["source"], folder)
    return done, len(rows) - done


def linked(version):
    """이어서 배우는 점수 규칙들 (2026-12-03: v5 는 v4 기록도 씀). phase2_reward.LINKED 에 있으면 그 묶음, 아니면 그 버전만."""
    try:
        from packing_planner.phase2_reward import LINKED
        return list(LINKED) if version in LINKED else [version]
    except ImportError:
        return [version]


def past_episodes(db, source, objective, version, folder=RUNS, limit=PAST, code=None):
    """지난 학습 기록(오래된 것부터)을 파일로 꺼낸다. 같은 곳(source) · 같은 목적함수 · 같은 점수 규칙 · 같은 입력 수만.
    code: 주면 같은 코드 번호(학습에 영향을 주는 파일, yolo_final_loop.code_id)의 기록만 (2026-12-02)."""
    if db is None:
        return []
    out, cache = [], Path(folder) / "episodes_db"
    try:
        q = {"source": source, "mode": "train", "used": True, "objective": objective, "score_version": {"$in": linked(version)},
             "inputs": INPUTS}
        if code:
            q["code"] = code
        docs = list(db[EPISODE].find(q, {"steps": 1, "result": 1, "saved_at": 1}).sort("saved_at", -1).limit(limit))
    except Exception as e:
        print(f"  [DB] 지난 기록을 못 읽음({type(e).__name__}) → 이번 기록만으로 배움")
        return []
    for d in reversed(docs):
        p = cache / f"{d['_id']}.pt"
        if not p.is_file():
            cache.mkdir(parents=True, exist_ok=True)
            p.write_bytes(zlib.decompress(bytes(d["steps"])))
            p.with_suffix(".json").write_text(json.dumps(d["result"], ensure_ascii=False))
        out.append(p)
    return out


def by_combo(rows):
    out = {}
    for r in rows:
        out.setdefault(r.get("combo") or "-", []).append(r)
    return {k: (len(v), sum(bool(x.get("all_loaded")) for x in v), sum(x.get("score") or 0 for x in v) / len(v)) for k, v in sorted(out.items())}


def summary(db, version=""):
    q = {"mode": "train", **({"score_version": version} if version else {})}
    rows = list(db[EPISODE].find(q, {"steps": 0, "result": 0}))
    if not rows:
        print("저장된 학습 기록 없음")
    for src in sorted({r["source"] for r in rows}):
        part = [r for r in rows if r["source"] == src]
        print(f"[{src}] 에포크 {len(part)}, 성공 {sum(bool(r.get('all_loaded')) for r in part)}, 평균 점수 "
              f"{sum(r.get('score') or 0 for r in part) / len(part):+.2f}")
        for combo, (n, ok, score) in by_combo(part).items():
            print(f"   {combo:34} {n:3}번  성공 {ok:3}  평균 {score:+7.2f}")
    for u in list(db[UPDATE].find({}, {"checkpoint": 0}).sort("time", -1).limit(10)):
        s = u["stats"]
        print(f"갱신 {u['time']} [{u['source']}] 에포크 {s['episodes']} + 지난 기록 {s.get('past', 0)}  엔트로피 {s['entropy'][0]} → {s['entropy'][1]} "
              f"(무작위 {s['entropy_uniform']})  실패한 선택 {s['failed_steps']}개 중 오름 {s['failed_up']}  모델 {u['model_before']} → {u['model_after']}")


def recent(db, last=20, version=""):
    """최근 에피소드 · 갱신을 표로 (2026-12-02). version 을 주면 그 점수 규칙만."""
    q = {"score_version": version} if version else {}
    n = db[EPISODE].count_documents(q)
    print(f"{EPISODE} {n}개" + (f" (점수 규칙 {version})" if version else "") + f" · 최근 {min(last, n)}개")
    print(f"  {'시각':19} {'구분':12} {'조합':30} {'끝':22} {'담김':>4} {'점수':>8}  갱신에 씀")
    for d in reversed(list(db[EPISODE].find(q, {"steps": 0, "result": 0}).sort("time", -1).limit(last))):
        print(f"  {str(d.get('time', ''))[:19]:19} {str(d.get('mode', ''))[:12]:12} {str(d.get('combo', ''))[:30]:30} {str(d.get('end', ''))[:22]:22} "
              f"{d.get('loaded', 0):>4} {d.get('score') or 0:>+8.2f}  {'예' if d.get('used') else '-'}")
    ids = [d["_id"] for d in db[EPISODE].find(q, {"_id": 1})] if version else None
    uq = {"episodes": {"$in": ids}} if version else {}
    ups = list(db[UPDATE].find(uq, {"checkpoint": 0}).sort("time", -1).limit(5))
    print(f"{UPDATE} 최근 {len(ups)}개")
    for u in reversed(ups):
        s = u.get("stats", {})
        print(f"  {u['time']} 에포크 {s.get('episodes')} · 가치망만 {s.get('warmup', '-')} · 가치망 오차 {s.get('value_loss')} · "
              f"엔트로피 {s.get('entropy')} · 모델 {u['model_before']} → {u['model_after']}")


def backup(db, out, version=""):
    """DB 전체(또는 한 점수 규칙)를 로컬 파일로 (2026-12-02): RLEpisode.jsonl · RLUpdate.jsonl, 바이너리(선택 기록 · 모델)는
    models/<해시>.pt 로 빼고 그 경로를 적는다. 같은 파일이면 다시 쓰지 않는다. 접속 정보는 남기지 않는다."""
    import hashlib
    out = Path(out)
    (out / "models").mkdir(parents=True, exist_ok=True)

    def clean(d):
        for k, v in list(d.items()):
            if isinstance(v, (bytes, bytearray)):
                h = hashlib.sha256(v).hexdigest()[:12]
                f = out / "models" / f"{h}.pt"
                if not f.is_file():
                    f.write_bytes(bytes(v))
                d[k] = f"models/{h}.pt"
            elif isinstance(v, dict):
                clean(v)
        return d
    q = {"score_version": version} if version else {}
    n = {}
    for name, query in ((EPISODE, q), (UPDATE, {"reward": version} if version else {})):
        tmp = out / f"{name}.jsonl.tmp"
        with tmp.open("w", encoding="utf-8") as f:
            n[name] = 0
            for d in db[name].find(query).sort("time", 1):
                f.write(json.dumps(clean(d), ensure_ascii=False, default=str) + "\n")
                n[name] += 1
        tmp.replace(out / f"{name}.jsonl")
    print(f"백업: {out} · {EPISODE} {n[EPISODE]}개 · {UPDATE} {n[UPDATE]}개" + (f" (점수 규칙 {version})" if version else ""))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("cmd", choices=("summary", "check", "sync", "export", "models", "model", "backup", "recent"))
    ap.add_argument("--last", type=int, default=20, help="recent: 최근 몇 개")
    ap.add_argument("--version", default="", help="backup: 이 점수 규칙(score_version)의 에피소드만 (예: item_v4). 비우면 전부")
    ap.add_argument("--output", type=Path)
    ap.add_argument("--id", help="모델 번호 (models 로 확인)")
    a = ap.parse_args()
    db = connect()
    if db is None:
        sys.exit(1)
    if a.cmd == "check":                                     # 쓰지 않고 연결만 확인
        print(f"DB 연결됨: {DB_NAME} · {EPISODE} {db[EPISODE].count_documents({})}개 · {UPDATE} {db[UPDATE].count_documents({})}개")
    elif a.cmd == "summary":
        summary(db, a.version)
    elif a.cmd == "recent":
        recent(db, a.last, a.version)
    elif a.cmd == "sync":
        print("올림 {}개, 남음 {}개".format(*sync(db)))
    elif a.cmd == "models":
        for u in db[UPDATE].find({}, {"checkpoint": 0, "stats": 0}).sort("time", 1):
            print(u["model_after"], u["time"], u["source"], f"(이전 {u['model_before']})")
    elif a.output is None:
        sys.exit("--output 이 필요합니다")
    elif a.cmd == "backup":
        backup(db, a.output, a.version)
    elif a.cmd == "model":
        u = db[UPDATE].find_one({"model_after": a.id})
        if u is None:
            sys.exit(f"모델 {a.id} 없음")
        if a.output.exists():
            sys.exit(f"{a.output} 가 이미 있습니다 (덮어쓰지 않음)")
        a.output.write_bytes(zlib.decompress(bytes(u["checkpoint"])))
        print(f"저장: {a.output}")
    else:
        a.output.mkdir(parents=True, exist_ok=True)
        cols = ("_id", "time", "source", "mode", "combo", "box", "end", "loaded", "score", "all_loaded", "points", "failed", "positions", "model",
                "code", "objective", "cv_matches_truth", "used")
        with (a.output / "RLEpisode.csv").open("w", newline="", encoding="utf-8-sig") as f:
            w = csv.writer(f)
            w.writerow(cols)
            w.writerows([[d.get(c) for c in cols] for d in db[EPISODE].find({}, {"steps": 0, "result": 0}).sort("time", 1)])
        with (a.output / "RLUpdate.csv").open("w", newline="", encoding="utf-8-sig") as f:
            w = csv.writer(f)
            keys = ("loss", "value_loss", "mean_return", "entropy", "entropy_uniform", "times_uniform", "failed_steps", "failed_up", "past")
            w.writerow(("time", "source", "model_before", "model_after", *keys))
            w.writerows([[u["time"], u["source"], u["model_before"], u["model_after"], *[u["stats"].get(k) for k in keys]]
                         for u in db[UPDATE].find({}, {"checkpoint": 0}).sort("time", 1)])
        print(f"저장: {a.output}/RLEpisode.csv · RLUpdate.csv")


if __name__ == "__main__":
    main()
