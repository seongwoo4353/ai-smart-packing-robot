"""소스 트리에서 바로 pytest (colcon 설치 전에도): 옆 패키지 경로를 넣는다."""
import os
import sys

SRC = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
for pkg in ("pack_control_sim", "packing_planner"):
    p = os.path.join(SRC, pkg)
    if p not in sys.path:
        sys.path.insert(0, p)
os.environ.setdefault("PACKING_PLANNER_CONFIG", os.path.join(SRC, "packing_planner", "config"))
