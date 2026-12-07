"""한 번 실행: 장면 하나를 baseline 또는 LLM 에이전트로 포장.

예)
  python3 run.py --scene data/scenes/s1_four.json --mode baseline
  python3 run.py --scene data/scenes/s1_four.json --mode llm --fault 2:offset:25:0
  python3 run.py --scene data/scenes/s3_oreo_jelly2.json --mode llm --fault 1:drop --cameras
"""
from __future__ import annotations

import argparse
import json
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT))

from agent.baseline import run_baseline                       # noqa: E402
from agent.data_store import DataStore, ensure_openai_key, load_config  # noqa: E402
from agent.perception import Detector, load_scene             # noqa: E402
from agent.robot_sim import SimObserver, SimRobot, parse_faults  # noqa: E402
from agent.session import PackingSession                      # noqa: E402

DEFAULT_REQUEST = "작업대 위 물건을 모두 포장해 줘. 물건이 다 들어가는 가장 작은 상자를 골라."


def make_session(cfg, scene_path, faults, use_cameras, run_dir, seed=0) -> PackingSession:
    store = DataStore(cfg)
    det = Detector(cfg["detector"], load_scene(scene_path))
    return PackingSession(cfg, store, det, SimRobot(parse_faults(faults), seed=seed),
                          SimObserver(seed=seed + 1), run_dir, use_cameras=use_cameras)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--scene", required=True)
    ap.add_argument("--mode", choices=["baseline", "llm"], default="baseline")
    ap.add_argument("--fault", action="append", help="<step>:offset:<dx>:<dy> | <step>:drop | <step>:rotate")
    ap.add_argument("--cameras", action="store_true", help="실제 카메라로 사진 저장 (위치 판정은 아직 가상)")
    ap.add_argument("--request", default=DEFAULT_REQUEST)
    ap.add_argument("--config", default=None)
    ap.add_argument("--view", action="store_true", help="끝나면 3D 뷰어(runs/<실행>/view3d.html)를 브라우저로 연다")
    a = ap.parse_args()

    cfg = load_config(a.config)
    run_dir = ROOT / "runs" / f"{time.strftime('%Y%m%d_%H%M%S')}_{Path(a.scene).stem}_{a.mode}"
    s = make_session(cfg, a.scene, a.fault, a.cameras, run_dir)
    if a.mode == "baseline":
        out = run_baseline(s)
    else:
        if not ensure_openai_key(cfg):
            sys.exit("OPENAI_API_KEY 없음: 환경변수 또는 test/.env 에 넣으세요")
        from agent.llm_agent import run_llm_agent
        out = run_llm_agent(s, cfg, a.request)
    p = s.dump({"mode": a.mode, "faults": a.fault, "result": out})
    rep = s.report()
    print(json.dumps({"box_id": rep["box_id"], "finished": rep["finished"], "tried": rep["tried"],
                      "steps": [(x["step"], x["instance_id"], x["state"], x["tipped"]) for x in rep["steps"]]},
                     ensure_ascii=False))
    if a.mode == "llm":
        print(out.get("final_json") or out.get("final_text"))
    print(f"기록: {p}")
    if a.view:
        import subprocess
        subprocess.run([sys.executable, str(ROOT / "tools" / "view3d.py"), str(p),
                        "-o", str(p.parent / "view3d.html"), "--open"], check=False)


if __name__ == "__main__":
    main()
