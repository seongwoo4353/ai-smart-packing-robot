"""PackingSession 메서드를 LangChain tool 로 감싼다."""
from __future__ import annotations

import json

from langchain_core.tools import tool

from .session import PackingSession


def _j(d: dict) -> str:
    return json.dumps(d, ensure_ascii=False)


def build_tools(s: PackingSession) -> list:
    @tool
    def observe_table() -> str:
        """고정 카메라(C270)로 작업대를 찍고 물체 인식 결과를 받는다. 물건 instance_id 목록과 작업대 위 자세 기준 크기를 돌려준다."""
        return _j(s.observe_table())

    @tool
    def get_properties(product_ids: list[str]) -> str:
        """온톨로지 물성 딕셔너리(/ontology/dict)에서 크기[가로,세로,깊이]mm · 온도(cool/warm/hot) · 무게를 가져온다. 빈 리스트면 전체."""
        return _j(s.get_properties(product_ids))

    @tool
    def list_boxes() -> str:
        """우체국 상자 목록(내부 실측 mm, 부피 작은 순)과 물건 부피 합을 돌려준다."""
        return _j(s.list_boxes())

    @tool
    def try_pack(box_id: str, order: list[str] | None = None, group_same_kind: bool = False,
                 allow_tipping: bool | None = None) -> str:
        """상자 하나에 물건 배치를 계산한다(겹침 · 지지율 70% · RG2 손가락 공간 · 측정 여유 6mm 검사 포함).
        order: 투입 순서 instance_id 리스트(정리 방법). 없으면 큰 것부터 9가지 정렬 중 최선.
        group_same_kind: 같은 물건끼리 모으기. allow_tipping: 밀어서 세우기 · 눕히기 허용(기본 설정값).
        반환: plan_id, complete(다 들어갔는지), 단계별 배치, 높이, 이용률, 못 넣은 물건, 탈락 이유."""
        return _j(s.try_pack(box_id, order, group_same_kind, allow_tipping))

    @tool
    def optimize_motion(box_id: str, top_k: int = 3) -> str:
        """다 들어가는 상자가 정해지면 부른다. 그 상자에 다 들어가는 계획 후보(투입 순서 · 배치 · 세우기 여부)를 모두 만들어
        로봇 움직임(이동 거리 · 손목 회전 · 밀어서 세우기 횟수 → 예상 시간)이 가장 작은 순으로 plan_id 와 함께 돌려준다."""
        return _j(s.optimize_motion(box_id, top_k))

    @tool
    def commit_plan(plan_id: str, reason: str) -> str:
        """계획을 확정한다. 더 작은 상자를 모두 시도해 실패한 경우에만 확정된다. reason 에 고른 이유(정리 방법)를 쓴다."""
        return _j(s.commit_plan(plan_id, reason))

    @tool
    def pack_most() -> str:
        """모든 상자를 try_pack 했는데 어느 상자에도 다 안 들어갈 때만 부른다. 가장 큰 상자에 조건을 지키며 최대한(부피 최대) 넣는
        계획(plan_id)과 다음 상자로 남길 물건 목록을 돌려준다."""
        return _j(s.pack_most())

    @tool
    def optimize_route() -> str:
        """commit_plan 다음, 실행 전 마지막 계산. 확정한 배치는 그대로 두고 놓는 순서만 바꿔 로봇 이동이 가장 빠른 경로를 계산한다.
        이것을 부르기 전에는 execute_next_step 이 막힌다."""
        return _j(s.optimize_route())

    @tool
    def start_next_box() -> str:
        """final_check 가 left_on_table(남은 물건)을 알려 주면 부른다. 지금 상자를 닫고 남은 물건으로 상태를 새로 정의한다.
        그 다음은 남은 물건만으로 처음처럼 작은 상자부터 다시 판단한다."""
        return _j(s.start_next_box())

    @tool
    def execute_next_step() -> str:
        """확정 계획의 다음 물건을 로봇이 집어 상자에 놓는다. 직전 단계가 확인(verify)되어야 실행된다."""
        return _j(s.execute_next_step())

    @tool
    def verify_step() -> str:
        """방금 놓은 물건을 손목 카메라(RealSense)와 고정 카메라로 확인한다.
        status: ok / offset(위치 어긋남) / rotated(90° 돌아감) / collision(겹침 · 상자 밖) / missing(없음)."""
        return _j(s.verify_step())

    @tool
    def retry_step() -> str:
        """방금 단계 물건을 다시 집어 목표 자리에 놓는다 (횟수 제한 있음). 다음에 꼭 verify_step."""
        return _j(s.retry_step())

    @tool
    def accept_step(reason: str) -> str:
        """어긋났지만 물리 문제(겹침 · 상자 밖)가 없는 자리를 그대로 인정한다. 막힌 다음 단계가 있으면 replan_remaining 해야 한다."""
        return _j(s.accept_step(reason))

    @tool
    def replan_remaining() -> str:
        """이미 놓인 물건의 실제 자리는 그대로 두고, 남은 물건만 같은 상자에 다시 배치 계산한다."""
        return _j(s.replan_remaining())

    @tool
    def final_check() -> str:
        """모든 단계가 확인되었는지, 상자 전체 사진(고정 카메라)으로 최종 확인한다."""
        return _j(s.final_check())

    @tool
    def abort(reason: str) -> str:
        """작업을 멈추고 UI 에 이유를 알린다 (해결할 수 없을 때만)."""
        return _j(s.abort(reason))

    return [observe_table, get_properties, list_boxes, try_pack, optimize_motion, pack_most, commit_plan, optimize_route,
            execute_next_step, verify_step, retry_step, accept_step, replan_remaining, final_check, start_next_box, abort]
