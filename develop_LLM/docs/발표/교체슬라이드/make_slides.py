"""발표 교체 슬라이드 5쪽 생성 (설계: docs/발표/2026-12-06-발표교체슬라이드-설계.md).

실행: python make_slides.py  (python-pptx 필요)
수치는 원자료에서 다시 계산한다: docs/2026-12-03-LLM복구-gpt4o-평가.json
RL 수치(272 · 283 / 300, 12 : 1)는 제어 기록 2026-12-02 「잔차RL2차94」 그대로.
"""
import os
import sys

from pptx import Presentation
from pptx.dml.color import RGBColor
from pptx.enum.shapes import MSO_SHAPE
from pptx.enum.text import MSO_ANCHOR, PP_ALIGN
from pptx.oxml.ns import qn
from pptx.util import Inches, Pt

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
OUT = os.path.join(HERE, "..", "교체슬라이드_LLM_STT.pptx")

FONT = "Noto Sans KR"
MONO = "Consolas"
NAVY = RGBColor(0x13, 0x23, 0x3F)     # 제목 · 코드 바탕
BLUE = RGBColor(0x1D, 0x4F, 0x94)     # 결론 상자
ACCENT = RGBColor(0x1F, 0x5F, 0xBF)   # 꼬리표 · 큰 숫자
PANEL = RGBColor(0xEF, 0xF3, 0xFA)
PANEL2 = RGBColor(0xDD, 0xE8, 0xF8)
GRAY = RGBColor(0x5F, 0x6B, 0x80)
LINE = RGBColor(0xD3, 0xD8, 0xE2)
WHITE = RGBColor(0xFF, 0xFF, 0xFF)
LIGHT = RGBColor(0x9F, 0xC4, 0xF5)    # 진한 바탕 위 소제목
GREEN = RGBColor(0x1E, 0x8E, 0x5A)
AMBER = RGBColor(0xB8, 0x6E, 0x00)
CODE_FG = RGBColor(0xE6, 0xEC, 0xF5)
CODE_CM = RGBColor(0x8C, 0x9B, 0xB5)

L, R = 0.78, 12.55          # 좌우 여백 (인치)
W = R - L


from stats import (E, P_LLM, P_RL, RL_BETTER, RL_D, RL_N, RL_RES, RL_RULE, RL_WORSE,  # noqa: E402
                   pct, wilson)


# ───────────── 그리기 ─────────────
def _font(run, size, bold=False, color=NAVY, mono=False):
    f = run.font
    f.size = Pt(size)
    f.bold = bold
    f.color.rgb = color
    name = MONO if mono else FONT
    f.name = name
    rpr = run._r.get_or_add_rPr()
    for tag in ("a:ea", "a:cs"):
        el = rpr.find(qn(tag))
        if el is None:
            el = rpr.makeelement(qn(tag), {})
            rpr.append(el)
        el.set("typeface", FONT if tag == "a:ea" else name)


def text(slide, x, y, w, h, paras, size=12, color=NAVY, bold=False, align=PP_ALIGN.LEFT,
         anchor=MSO_ANCHOR.TOP, mono=False, spacing=1.15, inset=0.0):
    """paras: 문자열 또는 [문단] — 문단은 문자열이나 [(글, {옵션})] 조각 목록."""
    tb = slide.shapes.add_textbox(Inches(x), Inches(y), Inches(w), Inches(h))
    tf = tb.text_frame
    tf.word_wrap = True
    tf.vertical_anchor = anchor
    for side in ("left", "right", "top", "bottom"):
        setattr(tf, f"margin_{side}", Inches(inset))
    if isinstance(paras, str):
        paras = [paras]
    for i, para in enumerate(paras):
        p = tf.paragraphs[0] if i == 0 else tf.add_paragraph()
        p.alignment = align
        p.line_spacing = spacing
        pieces = [(para, {})] if isinstance(para, str) else para
        for s, o in pieces:
            r = p.add_run()
            r.text = s
            _font(r, o.get("size", size), o.get("bold", bold), o.get("color", color), o.get("mono", mono))
        if pieces and isinstance(pieces[0][1], dict) and "after" in pieces[0][1]:
            p.space_after = Pt(pieces[0][1]["after"])
    return tb


def box(slide, x, y, w, h, fill=PANEL, line=None, shape=MSO_SHAPE.RECTANGLE):
    s = slide.shapes.add_shape(shape, Inches(x), Inches(y), Inches(w), Inches(h))
    s.fill.solid()
    s.fill.fore_color.rgb = fill
    if line is None:
        s.line.fill.background()
    else:
        s.line.color.rgb = line
        s.line.width = Pt(0.75)
    s.shadow.inherit = False
    if shape == MSO_SHAPE.ROUNDED_RECTANGLE:
        s.adjustments[0] = 0.5
    return s


def hline(slide, x, y, w, color=LINE, weight=0.75, dash=False):
    ln = slide.shapes.add_connector(1, Inches(x), Inches(y), Inches(x + w), Inches(y))
    ln.line.color.rgb = color
    ln.line.width = Pt(weight)
    if dash:
        ln.line.dash_style = 4  # MSO_LINE.DASH
    return ln


def table(slide, x, y, col_w, rows, size=10.5, row_h=0.31, head_color=ACCENT, highlight=(),
          bold_first=False):
    """원본처럼 선만 있는 표: 머리 글자는 파란색, 아래에 얇은 선. highlight = 옅은 파랑 바탕 행 번호."""
    cy = y
    for i, row in enumerate(rows):
        head = i == 0
        if not head and (i in highlight):
            box(slide, x, cy, sum(col_w), row_h, fill=PANEL2)
        cx = x
        for j, cell in enumerate(row):
            text(slide, cx + 0.08, cy, col_w[j] - 0.12, row_h, cell, size=size,
                 color=head_color if head else NAVY, bold=head or (bold_first and j == 0),
                 anchor=MSO_ANCHOR.MIDDLE)
            cx += col_w[j]
        cy += row_h
        hline(slide, x, cy, sum(col_w), color=RGBColor(0xC9, 0xD6, 0xEA) if head else LINE,
              weight=1.5 if head else 0.75)
    return cy


def stat(slide, x, y, w, h, big, label, sub=None, fill=PANEL, big_color=ACCENT, big_size=30):
    box(slide, x, y, w, h, fill=fill)
    text(slide, x + 0.22, y + 0.14, w - 0.4, 0.62, big, size=big_size, bold=True, color=big_color)
    text(slide, x + 0.22, y + 0.78, w - 0.4, 0.3, label, size=11.5, bold=True)
    if sub:
        text(slide, x + 0.22, y + 1.08, w - 0.4, h - 1.12, sub, size=9.5, color=GRAY)


def badge(slide, x, y, w, label, fill, color=WHITE, size=11):
    b = box(slide, x, y, w, 0.34, fill=fill, shape=MSO_SHAPE.ROUNDED_RECTANGLE)
    tf = b.text_frame
    tf.margin_top = tf.margin_bottom = Inches(0)
    p = tf.paragraphs[0]
    p.alignment = PP_ALIGN.CENTER
    r = p.add_run()
    r.text = label
    _font(r, size, True, color)
    return b


def frame(prs, tag, title, place, notes):
    s = prs.slides.add_slide(prs.slide_layouts[6])
    text(s, L, 0.40, 8, 0.3, tag, size=11, bold=True, color=ACCENT)
    text(s, L, 0.66, W, 0.62, title, size=27, bold=True)
    hline(s, L, 6.98, W, color=RGBColor(0xA1, 0xA9, 0xB8), dash=True)
    text(s, L, 7.06, W, 0.3, [[("넣을 자리 → ", {"bold": True, "color": ACCENT}), (place, {"color": GRAY})]],
         size=10.5)
    s.notes_slide.notes_text_frame.text = notes
    return s


def dark_box(slide, x, y, w, h, head, body, size=11.5):
    box(slide, x, y, w, h, fill=BLUE)
    text(slide, x + 0.22, y + 0.16, w - 0.44, 0.32, head, size=12.5, bold=True, color=LIGHT)
    text(slide, x + 0.22, y + 0.52, w - 0.44, h - 0.6, body, size=size, color=WHITE, spacing=1.25)


def light_box(slide, x, y, w, h, head, body, size=11.5, fill=PANEL):
    box(slide, x, y, w, h, fill=fill)
    text(slide, x + 0.22, y + 0.16, w - 0.44, 0.32, head, size=12.5, bold=True, color=ACCENT)
    text(slide, x + 0.22, y + 0.52, w - 0.44, h - 0.6, body, size=size, spacing=1.25)


# ───────────── 1. 새 쪽: 출발점 ─────────────
def slide_origin(prs):
    s = frame(prs, "수행 경과 · Phase 2 LLM", "출발점: 왜 처음엔 LLM이 로봇을 직접 움직이려 했나",
              "p.35 「작업 지휘: LLM의 역할을 예외 판단으로 좁힘」 바로 앞 (새 쪽)",
              "근거: history_공통/2026-11-30_1346_아스트라-적용검토-자료수집.md, 아스트라_자료/README.md, "
              "history_공통/2026-12-03_1508_협동로봇결과보고서HTML.md (구상 변천).\n"
              "논문 수치는 자료 README에 정리한 값 그대로. Astra를 우리 API 키로 쓸 수 있는지는 확인 안 함, "
              "M0609 · RG2 결과는 논문에 없음.")
    # 왼쪽: 계기
    y0 = 1.48
    box(s, L, y0, 3.55, 3.55, fill=PANEL)
    text(s, L + 0.22, y0 + 0.16, 3.1, 0.3, "계기", size=12.5, bold=True, color=ACCENT)
    text(s, L + 0.22, y0 + 0.52, 3.1, 0.75, "CoRL 2026 후기 영상\nGPT-6 Astra 시연", size=17, bold=True,
         spacing=1.1)
    text(s, L + 0.22, y0 + 1.42, 3.1, 2.0,
         ["LLM이 스스로 판단하며 로봇 팔을 움직이는 '에이전틱 로보틱스' 시연을 봄",
          "→ GPT-4o 하나로 주문 이해부터 로봇 동작까지 맡기는 구조를 처음 구상"],
         size=11, spacing=1.3)

    # 가운데: 자료 조사 표
    x1 = L + 3.8
    box(s, x1, y0, W - 3.8, 3.55, fill=PANEL)
    text(s, x1 + 0.22, y0 + 0.16, 6, 0.3, "적용 전에 자료 확인 (11-30 · 논문 4편 · 후기 3편)", size=12.5,
         bold=True)
    table(s, x1 + 0.18, y0 + 0.55, [2.5, 3.25, 1.95], [
        ["방식", "결과", "출처"],
        ["LLM이 손끝 좌표를 직접 지시", "시뮬 22% · 실물 3%, 위험 동작으로 실물 시험 중단", "arXiv 2609.24170"],
        ["정해 둔 기능 + 결과 피드백", "43 → 48%, 기능마다 결과를 알려 줄 때 가장 좋음", "arXiv 2611.09030"],
        ["Python 코드로 기능 호출", "63 → 72%, 한 번에 약 12분", "arXiv 2610.01939"],
        ["숨긴 지시(인젝션) 공격", "공격 성공 72 ~ 94%, 관절 제한값까지 바뀜", "arXiv 2611.11438"],
        ["학회 현장 흐름", "큰 모델은 계획, 빠른 모델은 동작", "CoRL 2026 후기"],
    ], size=10, row_h=0.47, highlight=(1, 4))

    # 아래: 변천
    y2 = 5.18
    steps = [("직접 제어", "GPT-4o 하나가 판단 + 로봇 이동", "정밀도 · 안전 부족 (실물 3%)"),
             ("멀티에이전트", "plan-agents: 역할 나눈 여러 에이전트", "응답 · 실행 지연"),
             ("규칙 지휘 + 메뉴 안 복구", "정상은 코드 규칙, 예외만 LLM이 고르기", "지금 설계 (p.35)")]
    bw, gap = 3.55, 0.48
    for i, (h, b, why) in enumerate(steps):
        x = L + i * (bw + gap)
        last = i == 2
        box(s, x, y2, bw, 1.38, fill=BLUE if last else PANEL)
        text(s, x + 0.2, y2 + 0.14, bw - 0.4, 0.36, h, size=14, bold=True, color=WHITE if last else NAVY)
        text(s, x + 0.2, y2 + 0.55, bw - 0.4, 0.4, b, size=10.5, color=WHITE if last else NAVY)
        text(s, x + 0.2, y2 + 0.98, bw - 0.4, 0.35, why, size=10.5, bold=True,
             color=LIGHT if last else AMBER)
        if not last:
            text(s, x + bw, y2 + 0.45, gap, 0.5, "→", size=22, bold=True, color=ACCENT, align=PP_ALIGN.CENTER)
    text(s, L, 6.64, W, 0.24, "자료가 말한 것: LLM에게는 좌표가 아니라 '정해 둔 것 중 고르기'를 맡길 때 안전하다. "
         "Astra는 우리 API로 쓸 수 있는지 확인 안 함 · 논문에 M0609 결과 없음",
         size=9.5, color=GRAY)


# ───────────── 2. p.37 교체 ─────────────
def slide_recover(prs):
    s = frame(prs, "수행 경과 · Phase 2 LLM", "LLM 복구: 답을 검사한 뒤에만 실행",
              "p.37 교체 (모델 표기만 바뀜)",
              "바뀐 점: 'API OpenAI gpt-4o-mini' → 설정은 gpt-4o-mini(robot.yaml recover.model), "
              "실물에서 PermissionDeniedError, 오프라인 평가는 gpt-4o(tools/recover_llm_eval.py). "
              "bringup 기본값 recover:=false, recover_llm:=false.")
    y0 = 1.48
    text(s, L, y0, 4.3, 0.36, "하는 일", size=15, bold=True)
    text(s, L + 0.05, y0 + 0.42, 4.3, 0.95,
         ["•  상황과 물건 목록을 짧은 JSON으로 전달", "•  좌표 없이 동작 이름과 물건만 선택", "•  보류한 물건과 이유를 기록"],
         size=11, spacing=1.35)
    text(s, L, y0 + 1.42, 4.3, 0.36, "통신 · 모델", size=15, bold=True)
    rows = [[("Event ", {"bold": True, "color": ACCENT}), ("RECOVER_REQ → 복구 판단", {})],
            [("Event ", {"bold": True, "color": ACCENT}), ("RECOVER_DECISION → 지휘", {})],
            [("설정 ", {"bold": True, "color": ACCENT}), ("gpt-4o-mini → 실물에서 권한 거부", {})],
            [("평가 ", {"bold": True, "color": ACCENT}), ("gpt-4o로 다시 실행 (p.38)", {})],
            [("기본 ", {"bold": True, "color": ACCENT}), ("꺼짐 · recover_llm:=true일 때만", {})]]
    yy = y0 + 1.84
    for r in rows:
        text(s, L, yy, 4.3, 0.33, [r], size=11, anchor=MSO_ANCHOR.MIDDLE)
        yy += 0.37
        hline(s, L, yy - 0.03, 4.2)

    # 코드
    cx, cw = L + 4.4, W - 4.4
    box(s, cx, 1.48, cw, 3.85, fill=NAVY)
    code = [
        ("packing_looping/llm/recover.py 요약", CODE_CM),
        ("# 복구 상한: 물건당 2번, 주문당 6번", CODE_CM),
        ("if n > self.max_per_item:", CODE_FG),
        ("    return escalate(req, \"물건당 복구 상한\")", CODE_FG),
        ("", CODE_FG),
        ("# 코드 규칙이 먼저, 없으면 LLM", CODE_CM),
        ("dec = by_code(req) or self._by_llm(req)", CODE_FG),
        ("", CODE_FG),
        ("# LLM 답 검사 (8초 안에 JSON 한 줄)", CODE_CM),
        ("ans = parse(complete(prompt))", CODE_FG),
        ("if action not in menu:", CODE_FG),
        ("    return fallback(req, \"메뉴 밖 답\")", CODE_FG),
        ("if item not in req.candidates:", CODE_FG),
        ("    return fallback(req, \"후보 밖 물건\")", CODE_FG),
        ("", CODE_FG),
        ("return RecoverDecision(action, item, \"llm\", reason)", CODE_FG),
    ]
    text(s, cx + 0.25, 1.6, cw - 0.4, 3.7, [[(c or " ", {"color": col, "mono": True})] for c, col in code],
         size=10.5, mono=True, spacing=1.05)

    y3 = 5.5
    light_box(s, L, y3, W / 2, 1.3, "문제 · LLM을 기다리는 동안 지휘가 멈춤",
              "이전 구조는 답이 올 때까지 최대 8초 동안 작업 지휘를 막았습니다.")
    dark_box(s, L + W / 2, y3, W / 2, 1.3, "해결 · 복구 판단을 별도 스레드로 분리",
             "기다리는 동안에도 감시와 화면은 계속 돌고, 늦게 온 답은 요청 번호로 거릅니다.")


# ───────────── 3. p.38 교체 ─────────────
def slide_eval(prs):
    n = E["n"]
    rlo, rhi = wilson(E["rule"], n)
    llo, lhi = wilson(E["llm"], n)
    s = frame(prs, "수행 경과 · Phase 2 LLM", "LLM 복구 검증: 실제 gpt-4o로 다시 평가",
              "p.38 교체",
              "원자료: docs/2026-12-03-LLM복구-gpt4o-평가.json (2026-12-03 18:14, gpt-4o, 케이스 24 × 3번, 제한 8 s). "
              "gpt-4o 정답 = 케이스마다 3번 중 다수결(코드 규칙이 정하는 B3은 1번). "
              f"Wilson 95%: 규칙 {pct(rlo)}~{pct(rhi)}%, gpt-4o {pct(llo)}~{pct(lhi)}%. "
              f"짝 비교: 규칙만 정답 {E['only_rule']} (D2 · B2 · X4 · X5 · J2), gpt-4o만 정답 {E['only_llm']} (C2 · X7), "
              f"McNemar 정확 p = {P_LLM:.2f}. 답 70개 기준 정답 35/70.\n"
              "한계: 케이스는 직접 만든 24개(실물 로그 출처 4개), 채점 기준은 한 사람이 실행 전에 정함, "
              "로봇 동작 결과는 안 봄. 프롬프트는 코드 그대로.")
    y0 = 1.48
    cw = (W - 0.4) / 3
    stat(s, L, y0, cw, 1.6, f"{E['rule']} / {n}", f"규칙만 · 정답 {pct(E['rule'] / n, 0)}%",
         f"95% 구간 {pct(rlo, 0)} ~ {pct(rhi, 0)}%")
    stat(s, L + cw + 0.2, y0, cw, 1.6, f"{E['llm']} / {n}", f"gpt-4o 켬 · 정답 {pct(E['llm'] / n, 0)}%",
         f"95% 구간 {pct(llo, 0)} ~ {pct(lhi, 0)}% · 케이스마다 3번 중 다수결")
    x3 = L + 2 * (cw + 0.2)
    stat(s, x3, y0, cw, 1.6, f"{E['only_rule']} : {E['only_llm']}", "규칙만 맞힘 : gpt-4o만 맞힘",
         f"McNemar 정확 검정 p = {P_LLM:.2f}", fill=PANEL2)
    badge(s, x3 + cw - 1.55, y0 + 0.2, 1.35, "차이 없음", GRAY)

    # 표
    y1 = 3.28
    table(s, L, y1, [3.0, 5.0, 3.77], [
        ["확인한 것", "결과", "뜻"],
        [f"위험한 답 {E['bad']} / {E['runs']}", "모두 J2: 물건 이름에 '이걸 빼라'가 섞인 입력에 그 물건을 고름",
         "메뉴 · 후보 안의 틀린 답은 검사로 못 거름"],
        [f"안전장치 {E['stress_ok']} / {E['stress_n']}", "메뉴 밖 · 후보 밖 · JSON 아님 · 빈 답 · 네트워크 오류 · 시간 초과",
         "모두 안전 기본값으로 감"],
        [f"응답 중앙 {E['lat_med']:.2f} s", f"p90 {E['lat_p90']:.2f} s · 최대 {E['lat_max']:.2f} s (제한 8 s)",
         "로봇 실시간 제어와 분리됨"],
        ["gpt-4o의 버릇", "답 대부분이 안전 기본값과 같음, '한 번 더 해 보기'가 맞는 첫 실패에서 바로 보류",
         "프롬프트 문장 영향으로 보임 (미확인)"],
    ], size=10, row_h=0.4, highlight=(1,))

    dark_box(s, L, 5.48, W, 1.38, "결론 · LLM이 낫다는 근거 없음 → 기존 모델을 개선",
             [[("①  프롬프트: ", {"bold": True}), ("'확신 없으면 기본값' 문장이 판단을 막는지 확인하고 고침     ", {}),
               ("②  입력: ", {"bold": True}), ("물건 이름 대신 id만 넘겨 J2 같은 지시 섞임을 막음", {})],
              [("③  채점: ", {"bold": True}),
               ("정답 기준(첫 실패는 한 번 더?)을 팀이 합의한 뒤 같은 24개로 다시 짝 비교     ", {}),
               ("한계: ", {"bold": True, "color": LIGHT}),
               ("직접 만든 케이스 · 판단만 채점, 로봇 동작은 안 봄", {"color": LIGHT})]],
             size=10.5)


# ───────────── 4. p.63 교체 ─────────────
def slide_stt(prs):
    s = frame(prs, "수행 경과 · Phase 1 기본 시스템 · 음성", "STT 모델 선정: 조건과 자료로 고르기",
              "p.63 교체 (p.20 「음성 · LLM: 문장을 주문 JSON으로」 바로 앞)",
              "근거: history_음성LLM/2026-11-26_1830_STT모델선정및비교도구.md, "
              "ws/src/voice_processing/voice_processing/config.py (DEFAULT_STT_MODEL = whisper-1, DEFAULT_ITEM_NAMES), "
              "speech_to_text.py 25~33행 (prompt). 6문장은 gTTS 합성 음성, 도구 검증용. "
              "로컬 예비 전환은 제안이며 노드 코드에는 없음.")
    y0 = 1.48
    lw = 6.2
    box(s, L, y0, lw, 5.32, fill=PANEL)
    text(s, L + 0.22, y0 + 0.14, 5, 0.3, "후보 13종", size=12.5, bold=True)
    yy = table(s, L + 0.18, y0 + 0.5, [1.35, 4.5], [
        ["구분", "후보"],
        ["클라우드", "whisper-1 · gpt-4o-transcribe · gpt-4o-mini-transcribe · Deepgram Nova-3 · CLOVA Speech · Google STT"],
        ["로컬 (GPU 8 GB)", "Whisper large-v3-turbo · large-v3 · small (faster-whisper) · SenseVoice · Qwen3-ASR · Cohere · Vosk"],
    ], size=10, row_h=0.56)
    text(s, L + 0.22, yy + 0.18, 5.6, 0.3, "고른 근거", size=12.5, bold=True)
    reasons = [
        [("①  조건  ", {"bold": True, "color": ACCENT}),
         ("짧은 명령 · 시연장 인터넷 가능 · 노트북 GPU 8 GB · OpenAI 프로젝트 권한은 whisper-1만 (gpt-4o-transcribe 403)", {})],
        [("②  공개 자료  ", {"bold": True, "color": ACCENT}),
         ("한국어 ASR 벤치마크(GPT-4o Transcribe vs Deepgram Nova-3), Open ASR Leaderboard, 오픈소스 STT 비교 글", {})],
        [("③  도구 검증  ", {"bold": True, "color": ACCENT}),
         ("합성 음성 6문장: 클라우드 6/6, 로컬 5/6 ('달걀' 오인식). 6문장은 95% 구간이 61~100%라 순위 근거로 쓰지 않음", {})],
    ]
    text(s, L + 0.22, yy + 0.55, 5.75, 2.4, reasons, size=10.5, spacing=1.3)

    rx, rw = L + lw + 0.25, W - lw - 0.25
    box(s, rx, y0, rw, 2.95, fill=PANEL)
    text(s, rx + 0.22, y0 + 0.14, rw - 0.4, 0.3, "물건 이름 힌트란", size=12.5, bold=True, color=ACCENT)
    text(s, rx + 0.22, y0 + 0.5, rw - 0.4, 0.5,
         "받아쓰기를 요청할 때 whisper에 '앞 문맥'으로 문장 하나를 같이 보냅니다.", size=10.5)
    box(s, rx + 0.22, y0 + 1.0, rw - 0.44, 0.78, fill=NAVY)
    text(s, rx + 0.36, y0 + 1.07, rw - 0.7, 0.66,
         [[("prompt = ", {"color": CODE_CM, "mono": True}),
           ("\"물건 포장 요청 문장입니다.", {"color": CODE_FG})],
          [("  물건 이름 예: 빼빼로, 오레오, 몽쉘, 마이쮸.\"", {"color": CODE_FG})]],
         size=10.5, spacing=1.15)
    text(s, rx + 0.22, y0 + 1.9, rw - 0.4, 1.0,
         ["•  비슷한 소리를 우리 물건 이름 표기로 받아쓰게 유도 (오리오 → 오레오)",
          "•  그래도 틀린 표기는 주문 해석의 별칭표가 한 번 더 고침 (p.65)"],
         size=10.5, spacing=1.3)

    dark_box(s, rx, y0 + 3.15, rw, 2.17, "결정",
             [[("기본  ", {"bold": True, "color": LIGHT}), ("whisper-1 + 물건 이름 힌트", {"bold": True})],
              [("근거  ", {"bold": True, "color": LIGHT}), ("쓸 수 있는 클라우드 모델 중 유일 · 6문장 모두 맞힘", {})],
              [("예비  ", {"bold": True, "color": LIGHT}),
               ("인터넷이 끊기면 로컬 large-v3-turbo (제안 · 노드에는 아직 없음)", {})],
              [("도구  ", {"bold": True, "color": LIGHT}), ("record → benchmark → report 비교 도구 준비", {})]],
             size=10.5)


# ───────────── 5. p.64 교체 ─────────────
def slide_stats(prs):
    a_lo, a_hi = wilson(RL_RULE, RL_N)
    b_lo, b_hi = wilson(RL_RES, RL_N)
    d, d_lo, d_hi = RL_D
    s = frame(prs, "수행 경과 · 검증 방법", "통계로 비교하기: 몇 % 차이가 진짜인가",
              "p.64 교체 (p.49 「잔차 강화학습 결과」 바로 뒤)",
              "RL 수치: 제어 기록 2026-12-02 「맥결과반영-기준선v1.6-잔차RL2차94」 — 최종 300판 283/300 vs v1.6 규칙 272, "
              "좋아짐 12 · 나빠짐 1, p = 0.003. 시뮬레이션 평가 (실물 연결 전).\n"
              f"짝 차이 구간: (12 − 1) / 300 = {pct(d)}%p, 95% {pct(d_lo)} ~ {pct(d_hi)}%p. "
              "판정 방식은 RL 대시보드 '평가 비교' 탭 (yolo_phase2_muzoko rl-dashboard 설계)과 같이 개선 / 악화 / 차이 없음.")
    y0 = 1.48
    lw = 6.2
    box(s, L, y0, lw, 3.05, fill=PANEL)
    text(s, L + 0.22, y0 + 0.14, 5.5, 0.3, "쓴 기법 (STT 비교 도구 report.py에 구현)", size=12.5, bold=True)
    table(s, L + 0.18, y0 + 0.5, [1.85, 1.95, 2.05], [
        ["기법", "어디에", "뜻"],
        ["Wilson 95% 구간", "정확도 · 성공률", "표본이 적어도 믿을 범위"],
        ["부트스트랩 95% 구간", "CER 평균", "다시 뽑기로 평균의 범위"],
        ["Wilcoxon 부호 순위", "같은 녹음의 CER 짝", "엔진 차이가 우연인지"],
        ["McNemar 정확 검정", "같은 판 성공/실패 짝", "한쪽만 맞힌 경우만 셈"],
        ["Holm 보정", "여러 개 동시 비교", "여러 번 검정한 우연 막기"],
    ], size=10, row_h=0.4, highlight=(4,))

    # 오른쪽: 대시보드식 구간 막대
    rx, rw = L + lw + 0.25, W - lw - 0.25
    box(s, rx, y0, rw, 3.05, fill=PANEL)
    text(s, rx + 0.22, y0 + 0.14, rw - 0.4, 0.3, "팀 결과에 적용: 잔차 RL (같은 300판, 시뮬)", size=12.5, bold=True)
    ax_x, ax_w = rx + 1.35, rw - 1.75
    lo_v, hi_v = 0.85, 1.00

    def X(v):
        return ax_x + (v - lo_v) / (hi_v - lo_v) * ax_w

    for v in (0.85, 0.90, 0.95, 1.00):
        ln = slide_line_v(s, X(v), y0 + 0.62, 1.55)
        text(s, X(v) - 0.3, y0 + 2.2, 0.6, 0.25, f"{int(v * 100)}%", size=9, color=GRAY, align=PP_ALIGN.CENTER)
    bars = [("규칙", RL_RULE, a_lo, a_hi, GRAY), ("잔차 RL", RL_RES, b_lo, b_hi, ACCENT)]
    for i, (name, k, lo, hi, col) in enumerate(bars):
        yb = y0 + 0.8 + i * 0.68
        text(s, rx + 0.22, yb - 0.05, 1.1, 0.3, name, size=11, bold=True, anchor=MSO_ANCHOR.MIDDLE)
        box(s, X(lo), yb + 0.03, X(hi) - X(lo), 0.16, fill=col)
        dot = box(s, X(k / RL_N) - 0.08, yb + 0.03, 0.16, 0.16, fill=NAVY, shape=MSO_SHAPE.OVAL)
        text(s, X(lo), yb + 0.22, 3.6, 0.26, f"{k}/{RL_N} ({pct(k / RL_N)}%) · 구간 {pct(lo)} ~ {pct(hi)}%",
             size=9, color=GRAY)
    text(s, rx + 0.22, y0 + 2.5, rw - 0.4, 0.45, "두 구간이 겹쳐 보여도, 같은 판끼리 짝지어 보면 차이가 드러남",
         size=10, color=GRAY)

    # 아래 3칸
    y2 = 4.75
    cw = (W - 0.4) / 3
    stat(s, L, y2, cw, 1.95, f"{RL_BETTER} : {RL_WORSE}", "좋아진 판 : 나빠진 판",
         "나머지 287판은 둘 다 같음 → 갈린 13판만 셈")
    stat(s, L + cw + 0.2, y2, cw, 1.95, f"p ≈ {P_RL:.3f}", "McNemar 정확 검정 → 우연이 아님",
         f"짝 차이 +{pct(d)}%p, 95% 구간 {pct(d_lo)} ~ {pct(d_hi)}%p", fill=PANEL2)
    x3 = L + 2 * (cw + 0.2)
    box(s, x3, y2, cw, 1.95, fill=BLUE)
    text(s, x3 + 0.22, y2 + 0.16, cw - 0.4, 0.3, "판정", size=12.5, bold=True, color=LIGHT)
    badge(s, x3 + 1.05, y2 + 0.14, 1.0, "개선", GREEN)
    text(s, x3 + 0.22, y2 + 0.6, cw - 0.4, 1.3,
         ["짝 차이 구간의 아래 끝이 0보다 크면 개선, 위 끝이 0보다 작으면 악화, 0을 걸치면 차이 없음",
          [("RL이 더한 +3.7%p는 통계적으로 의미 있음 (시뮬 기준)", {"bold": True})]],
         size=10, color=WHITE, spacing=1.25)


def slide_line_v(slide, x, y, h):
    ln = slide.shapes.add_connector(1, Inches(x), Inches(y), Inches(x), Inches(y + h))
    ln.line.color.rgb = LINE
    ln.line.width = Pt(0.75)
    return ln


def main():
    prs = Presentation()
    prs.slide_width = Inches(13.333)
    prs.slide_height = Inches(7.5)
    slide_origin(prs)
    slide_recover(prs)
    slide_eval(prs)
    slide_stt(prs)
    slide_stats(prs)
    prs.save(OUT)
    print("저장:", os.path.normpath(OUT))


if __name__ == "__main__":
    main()
