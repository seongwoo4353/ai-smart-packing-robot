"""STT 문장 → 주문 JSON (docs/인터페이스.md "주문 JSON" 초안 + 제안 필드).

기존 get_keyword.py 는 "hammer / pos1" 문자열을 split 해서 썼다.
여기서는 Structured Outputs(json_schema, strict)로 형식을 강제해 파싱 실패를 없앤다.
"""
import json

from voice_processing.config import DEFAULT_LLM_MODEL, ITEM_ALIASES

# LLM 이 채우는 부분. order_id, raw_text 는 코드가 채운다. (order_id 는 ok 로 확정될 때 노드가 붙인다, 그 전에는 None)
ORDER_SCHEMA = {
    "type": "object",
    "properties": {
        "order_status": {"type": "string", "enum": ["ok", "need_clarification", "not_order"]},
        # 적재 방식 (Phase 1): simple = 그냥 적재, group = 같은 물체끼리
        "mode": {"type": "string", "enum": ["simple", "group"]},
        "items": {
            "type": "array",
            "items": {
                "type": "object",
                "properties": {
                    "name": {"type": "string"},
                    "count": {"type": "integer"},
                },
                "required": ["name", "count"],
                "additionalProperties": False,
            },
        },
        "conditions": {"type": "array", "items": {"type": "string"}},
        "question": {"type": "string"},
    },
    "required": ["order_status", "mode", "items", "conditions", "question"],
    "additionalProperties": False,
}

SYSTEM_PROMPT = """당신은 협동로봇 포장 시스템의 주문 분석기입니다.
사용자 문장에서 포장할 물건, 수량, 포장 조건을 뽑아 JSON 으로만 답합니다.

<물건 목록>
{item_names}

<별칭 (같은 물건, 받아쓰기 오류 포함)>
{aliases}

<규칙>
- name 은 반드시 물건 목록의 이름 그대로 쓴다. 별칭이나 비슷하게 잘못 받아 적힌 이름은 목록 이름으로 바꾼다. ("몽셸" → "몽쉘", "페페로" → "빼빼로")
- 목록에 없는 물건을 요청하면 order_status="need_clarification", question 에 무엇을 확인할지 한국어 한 문장으로 쓴다.
- 수량이 "두 개", "세 개"처럼 말로 나오면 정수로 바꾼다. 물건을 말했는데 수량 언급이 없으면 1.
- 물건을 말하지 않고 "적재 진행해 줘", "포장 진행해 줘", "포장 시작해"처럼 명령만 하면 order_status="ok", items=[] (선반 위 물건 전부라는 뜻).
- 문장에 호출어("헤이 로키", "헬로 로키")가 섞여 있으면 무시한다.
- mode: "같은 것끼리", "종류별로 모아서"처럼 같은 물체끼리 모으라는 말이 있으면 "group", 없으면 "simple".
- conditions 에는 포장 방식 요청을 짧은 한국어 문장으로 넣는다. (예: "깨지지 않게", "차갑게") 없으면 [].
- 포장 요청이 아닌 말(인사, 잡담)이면 order_status="not_order", items=[].
- 모호해서 물건이나 수량을 정할 수 없으면 order_status="need_clarification".
- "몇 개", "조금", "여러 개"처럼 수량이 정해지지 않은 말은 1로 바꾸지 말고 order_status="need_clarification" (몇 개인지 묻는다).
- 상자는 시스템이 자동으로 고른다. "1호"·"큰 상자"처럼 상자를 말해도 물건이나 수량이 아니므로 무시한다.
  (예: "상자 1호에 적재 해줘" → order_status="ok", items=[]. 여기서 1은 수량이 아니다)
- 문제가 없으면 order_status="ok", question="".
"""


def _norm(text):
    """별칭 비교용: 공백을 지운다."""
    return "".join((text or "").split())


class OrderParser:
    def __init__(self, client, item_names, model=DEFAULT_LLM_MODEL, aliases=None):
        self.client = client
        self.model = model
        self.item_names = list(item_names)
        src = ITEM_ALIASES if aliases is None else aliases
        self.aliases = {n: list(src.get(n, [])) for n in self.item_names}       # 목록에 있는 물건만
        self._alias_to_name = {_norm(a): n for n, al in self.aliases.items() for a in al}

    def parse(self, text, order_id=None):
        resp = self.client.chat.completions.create(
            model=self.model,
            temperature=0,
            messages=[
                {"role": "system",
                 "content": SYSTEM_PROMPT.format(
                     item_names="\n".join(f"- {n}" for n in self.item_names),
                     aliases="\n".join(f"- {n}: {', '.join(al)}" for n, al in self.aliases.items() if al) or "- 없음")},
                {"role": "user", "content": text},
            ],
            response_format={
                "type": "json_schema",
                "json_schema": {"name": "order", "strict": True, "schema": ORDER_SCHEMA},
            },
        )
        data = json.loads(resp.choices[0].message.content)
        return self._validate({"order_id": order_id, "raw_text": text, **data})

    def _validate(self, order):
        """LLM 결과를 코드로 한 번 더 검사한다 (하네스의 검증 단계)."""
        # LLM 이 별칭을 그대로 돌려준 경우 목록 이름으로 바꾸고, 같은 물건이 두 번 나오면 수량을 합친다
        merged = {}
        for it in order["items"]:
            name = self._alias_to_name.get(_norm(it["name"]), it["name"])
            merged[name] = merged.get(name, 0) + it["count"]
        order["items"] = [{"name": n, "count": c} for n, c in merged.items()]
        unknown = [it["name"] for it in order["items"] if it["name"] not in self.item_names]
        bad_count = [it["name"] for it in order["items"] if it["count"] < 1]
        # items == [] 는 "선반 위 물건 전부" (docs/대화흐름.md) 라서 되묻지 않는다.
        if order["order_status"] == "ok" and (unknown or bad_count):
            order["order_status"] = "need_clarification"
            if unknown:
                order["question"] = f"{', '.join(unknown)}은(는) 포장할 수 있는 물건 목록에 없어요. 다른 물건을 말씀해 주세요."
            else:
                order["question"] = f"{', '.join(bad_count)}의 수량을 다시 말씀해 주세요."
        return order
