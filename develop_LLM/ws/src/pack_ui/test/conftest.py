"""빌드 없이 시험: 옆 패키지 pack_core · pack_sim 을 경로에 넣는다."""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
for rel in ("..", "../../pack_core", "../../pack_sim"):
    p = os.path.normpath(os.path.join(HERE, rel))
    if p not in sys.path:
        sys.path.insert(0, p)
