"""발표 교체 슬라이드 5쪽을 HTML 하나로 만든다 (수치는 stats.py에서).

실행: python3 make_html.py  → ../교체슬라이드_LLM_STT.html
쪽 크기 1280 × 720. 브라우저 인쇄(PDF로 저장)하면 한 쪽에 한 장씩 나온다.
"""
import html
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from stats import (E, P_LLM, P_RL, RL_BETTER, RL_D, RL_N, RL_RES, RL_RULE, RL_WORSE,  # noqa: E402
                   pct, wilson)

OUT = os.path.normpath(os.path.join(HERE, "..", "교체슬라이드_LLM_STT.html"))

CSS = """
:root{--navy:#13233f;--blue:#1d4f94;--accent:#1f5fbf;--panel:#eff3fa;--panel2:#dde8f8;--gray:#5f6b80;
--line:#d3d8e2;--light:#9fc4f5;--green:#1e8e5a;--amber:#b86e00;--codefg:#e6ecf5;--codecm:#8c9bb5}
*{box-sizing:border-box;margin:0;padding:0}
html{background:#e9ecf1}
body{font-family:"Noto Sans KR","Noto Sans CJK KR","Malgun Gothic",sans-serif;color:var(--navy);
  font-size:15px;line-height:1.45;padding:24px 0}
.slide{position:relative;width:1280px;height:720px;margin:0 auto 24px;background:#fff;padding:40px 75px 0;
  display:flex;flex-direction:column;overflow:hidden;box-shadow:0 2px 10px rgba(0,0,0,.12)}
.tag{font-size:14.5px;font-weight:700;color:var(--accent)}
h1{font-size:36px;font-weight:700;line-height:1.25;margin:2px 0 20px;letter-spacing:-.3px}
.body{flex:1;display:flex;flex-direction:column;gap:20px;min-height:0}
.foot{height:50px;border-top:1px dashed #a1a9b8;margin-top:14px;padding-top:9px;font-size:14px;color:var(--gray)}
.foot b{color:var(--accent)}
.row{display:flex;gap:20px}
.panel{background:var(--panel);padding:16px 20px}
.panel.p2{background:var(--panel2)}
.dark{background:var(--blue);color:#fff;padding:16px 20px}
.dark h3{color:var(--light)}
h3{font-size:16.5px;font-weight:700;margin-bottom:8px}
h3.a{color:var(--accent)}
table{border-collapse:collapse;width:100%;font-size:13.5px}
th{color:var(--accent);text-align:left;font-weight:700;padding:7px 8px;border-bottom:2px solid #c9d6ea}
td{padding:7px 8px;border-bottom:1px solid var(--line);vertical-align:middle}
tr.hl td{background:var(--panel2)}
.big{font-size:40px;font-weight:700;color:var(--accent);line-height:1.15}
.lbl{font-size:15.5px;font-weight:700;margin-top:4px}
.sub{font-size:13px;color:var(--gray);margin-top:4px}
.badge{display:inline-block;border-radius:999px;color:#fff;font-weight:700;font-size:14.5px;padding:3px 20px}
.note{font-size:12.5px;color:var(--gray)}
.code{background:var(--navy);color:var(--codefg);font-family:Consolas,"DejaVu Sans Mono","Noto Sans CJK KR",monospace;
  font-size:14px;line-height:1.5;padding:16px 24px;white-space:pre}
.code .c{color:var(--codecm)}
ul.dots{list-style:none}
ul.dots li{padding-left:14px;position:relative;margin:3px 0}
ul.dots li:before{content:"•";position:absolute;left:0}
.kv div{padding:7px 0;border-bottom:1px solid var(--line)}
.kv b{color:var(--accent)}
.dark .kv div{border-color:rgba(255,255,255,.18)}
.dark .kv b{color:var(--light)}
.q{font-size:15px;font-weight:700;color:var(--accent)}
@media print{html,body{background:#fff;padding:0}.slide{margin:0;box-shadow:none;page-break-after:always}
  @page{size:1280px 720px;margin:0}}
"""


def esc(s):
    return html.escape(str(s))


def slide(tag, title, place, body, sid):
    return (f'<section class="slide" id="{sid}"><div class="tag">{esc(tag)}</div><h1>{esc(title)}</h1>'
            f'<div class="body">{body}</div>'
            f'<div class="foot"><b>넣을 자리 →</b> {esc(place)}</div></section>')


def table(head, rows, widths=None, hl=()):
    cols = "".join(f'<col style="width:{w}">' for w in widths) if widths else ""
    th = "".join(f"<th>{esc(h)}</th>" for h in head)
    trs = "".join(f'<tr class="{"hl" if i in hl else ""}">' + "".join(f"<td>{c}</td>" for c in r) + "</tr>"
                  for i, r in enumerate(rows, 1))
    return f"<table><colgroup>{cols}</colgroup><tr>{th}</tr>{trs}</table>"


def stat(big, lbl, sub, cls="panel", extra=""):
    return (f'<div class="{cls}" style="flex:1;position:relative">{extra}<div class="big">{big}</div>'
            f'<div class="lbl">{lbl}</div><div class="sub">{sub}</div></div>')


# ───────────── 1. 새 쪽 ─────────────
def s_origin():
    t = table(["방식", "결과", "출처"], [
        ["LLM이 손끝 좌표를 직접 지시", "시뮬 22% · 실물 3%, 위험 동작으로 실물 시험 중단", "arXiv 2609.24170"],
        ["정해 둔 기능 + 결과 피드백", "43 → 48%, 기능마다 결과를 알려 줄 때 가장 좋음", "arXiv 2611.09030"],
        ["Python 코드로 기능 호출", "63 → 72%, 한 번에 약 12분", "arXiv 2610.01939"],
        ["숨긴 지시(인젝션) 공격", "공격 성공 72 ~ 94%, 관절 제한값까지 바뀜", "arXiv 2611.11438"],
        ["학회 현장 흐름", "큰 모델은 계획, 빠른 모델은 동작", "CoRL 2026 후기 글"],
    ], ["32%", "45%", "23%"], hl=(1, 4))
    steps = [("직접 제어", "GPT-4o 하나가 판단 + 로봇 이동", "정밀도 · 안전 부족 (실물 3%)", False),
             ("멀티에이전트", "plan-agents: 역할 나눈 여러 에이전트", "응답 · 실행 지연", False),
             ("규칙 지휘 + 메뉴 안 복구", "정상은 코드 규칙, 예외만 LLM이 고르기", "지금 설계 (p.35)", True)]
    st = ""
    for i, (h, b, why, last) in enumerate(steps):
        cls = "dark" if last else "panel"
        col = "var(--light)" if last else "var(--amber)"
        st += (f'<div class="{cls}" style="flex:1"><h3 style="font-size:18px;color:{"#fff" if last else "var(--navy)"}">'
               f'{esc(h)}</h3><div style="font-size:14px">{esc(b)}</div>'
               f'<div style="font-size:14px;font-weight:700;color:{col};margin-top:8px">{esc(why)}</div></div>')
        if not last:
            st += '<div style="align-self:center;font-size:28px;font-weight:700;color:var(--accent)">→</div>'
    body = f"""
<div class="row" style="flex:1">
  <div class="panel" style="width:340px">
    <h3 class="a">계기</h3>
    <div style="font-size:22px;font-weight:700;line-height:1.3;margin-bottom:14px">CoRL 2026 후기 영상<br>GPT-6 Astra 시연</div>
    <div style="font-size:14.5px;line-height:1.7">LLM이 스스로 판단하며 로봇 팔을 움직이는 '에이전틱 로보틱스' 시연을 봄<br>
    → GPT-4o 하나로 주문 이해부터 로봇 동작까지 맡기는 구조를 처음 구상</div>
  </div>
  <div class="panel" style="flex:1">
    <h3>자료를 확인한 뒤 (11-30 · 논문 4편 · 후기 3편)</h3>
    {t}
    <div class="q" style="margin-top:10px">핵심 질문: 자유로운 판단을 어디까지 허용할 것인가?</div>
  </div>
</div>
<div class="row" style="gap:14px">{st}</div>
<div class="note" style="margin-top:-12px">자료가 말한 것: LLM에게는 좌표가 아니라 '정해 둔 것 중 고르기'를 맡길 때 안전하다 ·
Astra는 우리 API로 쓸 수 있는지 확인 안 함 · 논문에 M0609 결과 없음</div>"""
    return slide("수행 경과 · Phase 2 LLM", "출발점: 왜 처음엔 LLM이 로봇을 직접 움직이려 했나",
                 "p.35 「작업 지휘: LLM의 역할을 예외 판단으로 좁힘」 바로 앞 (새 쪽)", body, "s1")


# ───────────── 2. p.37 ─────────────
def s_recover():
    code = """<span class="c">packing_looping/llm/recover.py 요약</span>
<span class="c"># 복구 상한: 물건당 2번, 주문당 6번</span>
if n &gt; self.max_per_item:
    return escalate(req, "물건당 복구 상한")

<span class="c"># 코드 규칙이 먼저, 없으면 LLM</span>
dec = by_code(req) or self._by_llm(req)

<span class="c"># LLM 답 검사 (8초 안에 JSON 한 줄)</span>
ans = parse(complete(prompt))
if action not in menu:
    return fallback(req, "메뉴 밖 답")
if item not in req.candidates:
    return fallback(req, "후보 밖 물건")

return RecoverDecision(action, item, "llm", reason)"""
    body = f"""
<div class="row" style="flex:1">
  <div style="width:400px">
    <h3 style="font-size:19px">하는 일</h3>
    <ul class="dots" style="font-size:14.5px;margin-bottom:16px">
      <li>상황과 물건 목록을 짧은 JSON으로 전달</li><li>좌표 없이 동작 이름과 물건만 선택</li><li>보류한 물건과 이유를 기록</li></ul>
    <h3 style="font-size:19px">통신 · 모델</h3>
    <div class="kv" style="font-size:14.5px">
      <div><b>Event</b> RECOVER_REQ → 복구 판단</div><div><b>Event</b> RECOVER_DECISION → 지휘</div>
      <div><b>설정</b> gpt-4o-mini → 실물에서 권한 거부</div><div><b>평가</b> gpt-4o로 다시 실행 (p.38)</div>
      <div><b>기본</b> 꺼짐 · recover_llm:=true일 때만</div></div>
  </div>
  <div class="code" style="flex:1">{code}</div>
</div>
<div class="row" style="gap:0;height:120px">
  <div class="panel" style="flex:1"><h3 class="a">문제 · LLM을 기다리는 동안 지휘가 멈춤</h3>
    이전 구조는 답이 올 때까지 최대 8초 동안 작업 지휘를 막았습니다.</div>
  <div class="dark" style="flex:1"><h3>해결 · 복구 판단을 별도 스레드로 분리</h3>
    기다리는 동안에도 감시와 화면은 계속 돌고, 늦게 온 답은 요청 번호로 거릅니다.</div>
</div>"""
    return slide("수행 경과 · Phase 2 LLM", "LLM 복구: 답을 검사한 뒤에만 실행", "p.37 교체 (모델 표기만 바뀜)", body, "s2")


# ───────────── 3. p.38 ─────────────
def s_eval():
    n = E["n"]
    rlo, rhi = wilson(E["rule"], n)
    llo, lhi = wilson(E["llm"], n)
    badge = '<span class="badge" style="position:absolute;right:20px;top:20px;background:var(--gray)">차이 없음</span>'
    t = table(["확인한 것", "결과", "뜻"], [
        [f"위험한 답 {E['bad']} / {E['runs']}", "모두 J2: 물건 이름에 '이걸 빼라'가 섞인 입력에 그 물건을 고름",
         "메뉴 · 후보 안의 틀린 답은 검사로 못 거름"],
        [f"안전장치 {E['stress_ok']} / {E['stress_n']}", "메뉴 밖 · 후보 밖 · JSON 아님 · 빈 답 · 네트워크 오류 · 시간 초과",
         "모두 안전 기본값으로 감"],
        [f"응답 중앙 {E['lat_med']:.2f} s", f"p90 {E['lat_p90']:.2f} s · 최대 {E['lat_max']:.2f} s (제한 8 s)",
         "로봇 실시간 제어와 분리됨"],
        ["gpt-4o의 버릇", "답 대부분이 안전 기본값과 같음, '한 번 더 해 보기'가 맞는 첫 실패에서 바로 보류",
         "프롬프트 문장 영향으로 보임 (미확인)"],
    ], ["24%", "45%", "31%"], hl=(1,))
    body = f"""
<div class="row">
  {stat(f"{E['rule']} / {n}", f"규칙만 · 정답 {pct(E['rule'] / n, 0)}%", f"95% 구간 {pct(rlo, 0)} ~ {pct(rhi, 0)}%")}
  {stat(f"{E['llm']} / {n}", f"gpt-4o 켬 · 정답 {pct(E['llm'] / n, 0)}%",
        f"95% 구간 {pct(llo, 0)} ~ {pct(lhi, 0)}% · 케이스마다 3번 중 다수결")}
  {stat(f"{E['only_rule']} : {E['only_llm']}", "규칙만 맞힘 : gpt-4o만 맞힘", f"McNemar 정확 검정 p = {P_LLM:.2f}",
        "panel p2", badge)}
</div>
{t}
<div class="dark" style="margin-top:auto">
  <h3>결론 · LLM이 낫다는 근거 없음 → 기존 모델을 개선</h3>
  <div style="font-size:14px;line-height:1.7">
  <b>① 프롬프트:</b> '확신 없으면 기본값' 문장이 판단을 막는지 확인하고 고침 &nbsp;&nbsp;
  <b>② 입력:</b> 물건 이름 대신 id만 넘겨 J2 같은 지시 섞임을 막음<br>
  <b>③ 채점:</b> 정답 기준(첫 실패는 한 번 더?)을 팀이 합의한 뒤 같은 24개로 다시 짝 비교 &nbsp;&nbsp;
  <span style="color:var(--light)"><b>한계:</b> 직접 만든 케이스 · 판단만 채점, 로봇 동작은 안 봄</span></div>
</div>"""
    return slide("수행 경과 · Phase 2 LLM", "LLM 복구 검증: 실제 gpt-4o로 다시 평가", "p.38 교체", body, "s3")


# ───────────── 4. p.63 ─────────────
def s_stt():
    t = table(["구분", "후보"], [
        ["클라우드", "whisper-1 · gpt-4o-transcribe · gpt-4o-mini-transcribe · Deepgram Nova-3 · CLOVA Speech · Google STT"],
        ["로컬 (GPU 8 GB)", "Whisper large-v3-turbo · large-v3 · small (faster-whisper) · SenseVoice · Qwen3-ASR · Cohere · Vosk"],
    ], ["23%", "77%"])
    body = f"""
<div class="row" style="flex:1">
  <div class="panel" style="width:600px">
    <h3>후보 13종</h3>{t}
    <h3 style="margin-top:16px">고른 근거</h3>
    <div style="font-size:14px;line-height:1.65">
      <div><b style="color:var(--accent)">① 조건</b> 짧은 명령 · 시연장 인터넷 가능 · 노트북 GPU 8 GB · OpenAI 프로젝트 권한은 whisper-1만 (gpt-4o-transcribe 403)</div>
      <div><b style="color:var(--accent)">② 공개 자료</b> 한국어 ASR 벤치마크(GPT-4o Transcribe vs Deepgram Nova-3), Open ASR Leaderboard, 오픈소스 STT 비교 글</div>
      <div><b style="color:var(--accent)">③ 도구 검증</b> 합성 음성 6문장: 클라우드 6/6, 로컬 5/6 ('달걀' 오인식). 6문장은 95% 구간이 61~100%라 순위 근거로 쓰지 않음</div>
    </div>
  </div>
  <div style="flex:1;display:flex;flex-direction:column;gap:20px">
    <div class="panel">
      <h3 class="a">물건 이름 힌트란</h3>
      <div style="font-size:14px">받아쓰기를 요청할 때 whisper에 '앞 문맥'으로 문장 하나를 같이 보냅니다.</div>
      <div class="code" style="font-size:13.5px;padding:10px 14px;margin:10px 0"><span class="c">prompt =</span> "물건 포장 요청 문장입니다.
  물건 이름 예: 빼빼로, 오레오, 몽쉘, 마이쮸."</div>
      <ul class="dots" style="font-size:14px"><li>비슷한 소리를 우리 물건 이름 표기로 받아쓰게 유도 (오리오 → 오레오)</li>
        <li>그래도 틀린 표기는 주문 해석의 별칭표가 한 번 더 고침 (p.65)</li></ul>
    </div>
    <div class="dark" style="flex:1">
      <h3>결정</h3>
      <div class="kv" style="font-size:14px">
        <div><b>기본</b> <strong>whisper-1 + 물건 이름 힌트</strong></div>
        <div><b>근거</b> 쓸 수 있는 클라우드 모델 중 유일 · 6문장 모두 맞힘</div>
        <div><b>예비</b> 인터넷이 끊기면 로컬 large-v3-turbo (제안 · 노드에는 아직 없음)</div>
        <div style="border:0"><b>도구</b> record → benchmark → report 비교 도구 준비</div></div>
    </div>
  </div>
</div>"""
    return slide("수행 경과 · Phase 1 기본 시스템 · 음성", "STT 모델 선정: 조건과 자료로 고르기",
                 "p.63 교체 (p.20 「음성 · LLM: 문장을 주문 JSON으로」 바로 앞)", body, "s4")


# ───────────── 5. p.64 ─────────────
def s_stats():
    a_lo, a_hi = wilson(RL_RULE, RL_N)
    b_lo, b_hi = wilson(RL_RES, RL_N)
    d, d_lo, d_hi = RL_D
    t = table(["기법", "어디에", "뜻"], [
        ["Wilson 95% 구간", "정확도 · 성공률", "표본이 적어도 믿을 범위"],
        ["부트스트랩 95% 구간", "CER 평균", "다시 뽑기로 평균의 범위"],
        ["Wilcoxon 부호 순위", "같은 녹음의 CER 짝", "엔진 차이가 우연인지"],
        ["McNemar 정확 검정", "같은 판 성공/실패 짝", "한쪽만 맞힌 경우만 셈"],
        ["Holm 보정", "여러 개 동시 비교", "여러 번 검정한 우연 막기"],
    ], ["32%", "33%", "35%"], hl=(4,))
    # 구간 막대 (SVG)
    W_, x0, x1 = 470, 110, 450
    lo_v, hi_v = 0.85, 1.0

    def X(v):
        return x0 + (v - lo_v) / (hi_v - lo_v) * (x1 - x0)

    g = ""
    for v in (0.85, 0.90, 0.95, 1.0):
        g += (f'<line x1="{X(v):.1f}" x2="{X(v):.1f}" y1="8" y2="150" stroke="#d3d8e2"/>'
              f'<text x="{X(v):.1f}" y="168" font-size="12" fill="#5f6b80" text-anchor="middle">{int(v * 100)}%</text>')
    for i, (name, k, lo, hi, col) in enumerate([("규칙", RL_RULE, a_lo, a_hi, "#5f6b80"),
                                                 ("잔차 RL", RL_RES, b_lo, b_hi, "#1f5fbf")]):
        y = 30 + i * 70
        g += (f'<text x="0" y="{y + 6}" font-size="15" font-weight="700" fill="#13233f">{name}</text>'
              f'<rect x="{X(lo):.1f}" y="{y - 8}" width="{X(hi) - X(lo):.1f}" height="16" fill="{col}"/>'
              f'<circle cx="{X(k / RL_N):.1f}" cy="{y}" r="8" fill="#13233f"/>'
              f'<text x="{X(lo):.1f}" y="{y + 28}" font-size="12" fill="#5f6b80">'
              f'{k}/{RL_N} ({pct(k / RL_N)}%) · 구간 {pct(lo)} ~ {pct(hi)}%</text>')
    svg = f'<svg width="{W_}" height="175" viewBox="0 0 {W_} 175" font-family="Noto Sans KR,Noto Sans CJK KR,sans-serif">{g}</svg>'
    verdict = (f'<div class="dark" style="flex:1;position:relative"><h3>판정 <span class="badge" '
               f'style="background:var(--green);margin-left:30px">개선</span></h3>'
               f'<div style="font-size:13.5px;line-height:1.6">짝 차이 구간의 아래 끝이 0보다 크면 개선, 위 끝이 0보다 작으면 악화, '
               f'0을 걸치면 차이 없음<br><b>RL이 더한 +{pct(d)}%p는 통계적으로 의미 있음 (시뮬 기준)</b></div></div>')
    body = f"""
<div class="row">
  <div class="panel" style="width:600px"><h3>쓴 기법 (STT 비교 도구 report.py에 구현)</h3>{t}</div>
  <div class="panel" style="flex:1"><h3>팀 결과에 적용: 잔차 RL (같은 300판, 시뮬)</h3>{svg}
    <div class="note" style="font-size:13px">두 구간이 겹쳐 보여도, 같은 판끼리 짝지어 보면 차이가 드러남</div></div>
</div>
<div class="row" style="flex:1">
  {stat(f"{RL_BETTER} : {RL_WORSE}", "좋아진 판 : 나빠진 판", f"나머지 {RL_N - RL_BETTER - RL_WORSE}판은 둘 다 같음 → 갈린 13판만 셈")}
  {stat(f"p ≈ {P_RL:.3f}", "McNemar 정확 검정 → 우연이 아님", f"짝 차이 +{pct(d)}%p, 95% 구간 {pct(d_lo)} ~ {pct(d_hi)}%p", "panel p2")}
  {verdict}
</div>"""
    return slide("수행 경과 · 검증 방법", "통계로 비교하기: 몇 % 차이가 진짜인가",
                 "p.64 교체 (p.49 「잔차 강화학습 결과」 바로 뒤)", body, "s5")


def main():
    doc = (f'<!DOCTYPE html><html lang="ko"><head><meta charset="utf-8"><title>교체 슬라이드 · LLM · STT · 통계</title>'
           f'<style>{CSS}</style></head><body>'
           + s_origin() + s_recover() + s_eval() + s_stt() + s_stats() + "</body></html>")
    open(OUT, "w", encoding="utf-8").write(doc)
    print("저장:", OUT)


if __name__ == "__main__":
    main()
