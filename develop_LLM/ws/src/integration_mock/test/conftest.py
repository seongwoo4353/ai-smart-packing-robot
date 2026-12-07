"""소스 트리에서 바로 pytest 를 돌릴 수 있게 옆 패키지 경로를 넣는다 (colcon 설치 전에도 동작)."""
import os
import sys

SRC = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))
for pkg in ("integration_mock", "voice_processing", "packing_planner"):
    p = os.path.join(SRC, pkg)
    if p not in sys.path:
        sys.path.insert(0, p)
