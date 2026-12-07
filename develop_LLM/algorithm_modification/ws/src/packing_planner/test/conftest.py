"""알고리즘 시험은 시험 전용 고정 데이터(test/data/fixed/)로 돌린다 (2026-11-29).

실행용 시드(config/)는 DB 를 따라 바뀌므로, 몽쉘 밀어 놓기 같은 동작 시험이 DB 상품 변경에 깨지지 않게 분리했다.
실행용 시드와 DB 가 같은지는 test_db_seed.py 가 본다.
"""
import os

os.environ["PACKING_PLANNER_CONFIG"] = os.path.join(os.path.dirname(os.path.abspath(__file__)), "data", "fixed")
