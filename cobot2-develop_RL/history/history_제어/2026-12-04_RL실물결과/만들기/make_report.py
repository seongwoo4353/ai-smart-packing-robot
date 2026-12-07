"""강화학습(잔차 RL) 설정 · 진행 · 결과 HTML 보고서를 만든다.

입력: 같은 폴더의 runs.json (parse_runs.py 로 ~/.ros/log 에서 뽑은 12-04 실물 실행 기록)
      ../../2026-12-03_RL종합/표/*.csv (시뮬 결과)
출력: ../RL_설정_진행_결과.html (그림은 모두 HTML 안의 SVG, 파일 하나로 열림)

실행: python3 make_report.py
"""
from __future__ import annotations

import csv
import html
import json
from pathlib import Path

HERE = Path(__file__).resolve().parent
SIM_TABLES = HERE.parent.parent / '2026-12-03_RL종합' / '표'
OUT = HERE.parent / 'RL_설정_진행_결과.html'

ITEM_KO = {'OREO_original': '오레오', 'jelly_red': '마이쮸', 'chocoss': '초코송이',
           'chocopick': '초코픽', 'Diget': '다이제', 'chocob': '초코비', 'peppero_almond': '빼빼로'}
POSE_KO = {'flat': '눕힘(넓은면)', 'side': '옆면', 'end': '세움(끝면)', 'standing': '세움',
           'lying': '눕힘'}


def esc(text) -> str:
    return html.escape(str(text))


def read_csv(name: str) -> list[dict]:
    with open(SIM_TABLES / name, encoding='utf-8-sig') as f:
        return list(csv.DictReader(f))


# ---------------------------------------------------------------- 데이터
def sim_baseline_points() -> list[dict]:
    rows = []
    for row in read_csv('1_기준선_버전별_성공률.csv'):
        def pct(cell):
            return float(cell.split('(')[1].split('%')[0]) if '(' in cell else None
        rows.append({'ver': row['버전'], 'r3': pct(row['3종 (100판)']), 'r7': pct(row['7종 (300판)'])})
    return rows


def real_on_runs() -> list[dict]:
    runs = json.loads((HERE / 'runs.json').read_text(encoding='utf-8'))
    out = []
    for r in runs:
        if not r['on'] or not r['off']:
            continue
        dx, dy, dz = (float(v) for v in r['on'][3:6])
        out.append({'time': r['time'][:5], 'item': ITEM_KO.get(r['item'], r['item']),
                    'pose': POSE_KO.get(r['pose'], r['pose']),
                    'deeper': -dz, 'dxy': (dx * dx + dy * dy) ** 0.5,
                    'f_off': float(r['off'][3]), 'f_on': float(r['on'][6]),
                    'side_raw': float(r['raw'][1]) * 1000 if r['raw'] else None})
    return out


# 사용자 관찰 기준 자세별 결과 (history 2026-12-04_0920 표 + 오후 사용자 정리). O 성공 · X 실패 · △ 들었지만 문제
POSE_RESULTS = [
    # 물건, 자세, 오전 OFF, 오전 ON, 오후 OFF, 오후 ON, 메모
    ('오레오', '눕힘(넓은면)', 'O', 'O', 'O', 'O', '오후 재시험 안 함 (오전 결과 유지)'),
    ('오레오', '세움(끝면)', 'X', 'X', 'X', 'X', '계획 거절 OUT_OF_REACH: 키 222 mm, 팔 높이 한도 (미해결)'),
    ('마이쮸', '눕힘(넓은면)', 'O', 'O', 'O', 'O', '오전 결과 유지'),
    ('마이쮸', '옆면', 'O', 'O', 'O', 'O', '오전 결과 유지'),
    ('초코송이', '눕힘 · 옆면 · 세움', 'O', 'O', 'O', 'O', '3 자세 묶음, 오전 결과 유지'),
    ('초코픽', '세움', 'O', 'O', 'O', 'O', ''),
    ('초코픽', '눕힘', 'X', 'X', 'O', '△', 'ON 은 코드 버그로 무게중심 이동이 두 번 적용 (50 mm) → 기울었지만 들었음'),
    ('다이제', '세움', 'O', 'O', 'O', 'O', ''),
    ('다이제', '눕힘', 'X', 'X', 'O', 'O', '깊이 보정 후 둘 다 만족'),
    ('초코비', '세움', 'O', 'O', 'O', 'O', ''),
    ('초코비', '눕힘', 'X', 'X', 'O', 'O', '둘 다 들었지만 불안 (꼭짓점 근처를 쥠)'),
    ('빼빼로', '눕힘(넓은면)', None, None, 'O', 'X', 'ON: 정책이 2.7 mm 얕게 → 너무 위에서 멈춤'),
    ('빼빼로', '옆면', None, None, 'O', 'O', ''),
    ('빼빼로', '세움(끝면)', None, None, 'O', 'O', ''),
]


def count(col: int) -> tuple[int, int]:
    marks = [row[col] for row in POSE_RESULTS if row[col] is not None]
    weight = [3 if row[1].startswith('눕힘 · ') else 1 for row in POSE_RESULTS if row[col] is not None]
    ok = sum(w for m, w in zip(marks, weight) if m in ('O', '△'))
    return ok, sum(weight)


# ---------------------------------------------------------------- SVG 도구
def svg_open(w: int, h: int, label: str) -> str:
    return (f'<svg viewBox="0 0 {w} {h}" width="100%" role="img" aria-label="{esc(label)}" '
            f'style="max-width:{w}px">')


def text(x, y, s, cls='t2', anchor='start', size=12, weight=400) -> str:
    return (f'<text x="{x:.1f}" y="{y:.1f}" class="{cls}" text-anchor="{anchor}" '
            f'font-size="{size}" font-weight="{weight}">{esc(s)}</text>')


def sim_baseline_chart() -> str:
    """버전별 규칙 성공률 (3종 · 7종) + RL 결과 점."""
    pts = sim_baseline_points()
    w, h, l, r, t, b = 760, 340, 56, 150, 24, 56
    pw, ph = w - l - r, h - t - b
    y0, y1 = 50.0, 100.0

    def X(i):
        return l + pw * i / (len(pts) - 1)

    def Y(v):
        return t + ph * (1 - (v - y0) / (y1 - y0))

    out = [svg_open(w, h, '시뮬 기준선 버전별 규칙 성공률과 RL 결과')]
    for v in range(50, 101, 10):
        out.append(f'<line x1="{l}" x2="{l + pw}" y1="{Y(v):.1f}" y2="{Y(v):.1f}" class="grid"/>')
        out.append(text(l - 8, Y(v) + 4, f'{v}%', anchor='end', size=11))
    for i, p in enumerate(pts):
        out.append(text(X(i), h - b + 18, p['ver'], anchor='middle', size=11))
    out.append(text(l + pw / 2, h - 12, '시뮬 기준선 버전 (시뮬을 실물에 맞춘 순서)', anchor='middle', size=11))
    for key, cls, name in (('r3', 's1', '규칙 3종 (100판)'), ('r7', 's3', '규칙 7종 (300판)')):
        seg = [(X(i), Y(p[key]), p) for i, p in enumerate(pts) if p[key] is not None]
        d = ' '.join(f'{"M" if k == 0 else "L"}{x:.1f},{y:.1f}' for k, (x, y, _) in enumerate(seg))
        out.append(f'<path d="{d}" class="line {cls}"/>')
        for x, y, p in seg:
            out.append(f'<circle cx="{x:.1f}" cy="{y:.1f}" r="5" class="dot {cls}">'
                       f'<title>{name} {p["ver"]}: {p[key]:.0f}%</title></circle>')
        lx, ly, _ = seg[-1]
        out.append(text(lx + 12, ly + 4, name, cls='t1', size=12))
    stars = [(0, 61, 'PPO (처음부터) 61%'), (0, 73, '잔차 RL 1차 73%'), (len(pts) - 1, 94, '잔차 RL 2차 94%')]
    for i, v, name in stars:
        x, y = X(i), Y(v)
        out.append(f'<path d="M{x:.1f},{y - 8:.1f} L{x + 7:.1f},{y + 5:.1f} L{x - 7:.1f},{y + 5:.1f} Z" '
                   f'class="mark s2"><title>{name}</title></path>')
        dy = -14 if v == 94 else 4
        dx = -4 if v == 94 else 11
        anchor = 'end' if v == 94 else 'start'
        out.append(text(x + dx, y + dy, name, cls='t1', anchor=anchor, size=12, weight=600))
    out.append('</svg>')
    return ''.join(out)


def grouped_bar_chart() -> str:
    """오전(수정 전) vs 오후(수정 후) 자세별 성공 비율, PPO OFF / ON."""
    groups = [('오전 · 수정 전 (09:27~10:36)', count(2), count(3)),
              ('오후 · 수정 후 (12:02~14:05)', count(4), count(5))]
    lying = [('눕힘 3종만 · 오전', (0, 3), (0, 3)), ('눕힘 3종만 · 오후', (3, 3), (3, 3))]
    w, h, l, t, b = 760, 300, 56, 30, 64
    pw, ph = w - l - 20, h - t - b
    cats = groups + lying
    gw = pw / len(cats)
    bw = min(46, gw * 0.3)

    def Y(v):
        return t + ph * (1 - v / 100)

    out = [svg_open(w, h, '실물 자세별 성공 비율, 수정 전후, PPO OFF와 ON')]
    for v in range(0, 101, 25):
        out.append(f'<line x1="{l}" x2="{l + pw}" y1="{Y(v):.1f}" y2="{Y(v):.1f}" class="grid"/>')
        out.append(text(l - 8, Y(v) + 4, f'{v}%', anchor='end', size=11))
    for gi, (name, off, on) in enumerate(cats):
        cx = l + gw * (gi + 0.5)
        for k, ((ok, n), cls, tag) in enumerate(((off, 's1', 'OFF'), (on, 's2', 'ON'))):
            pct = 100 * ok / n
            x = cx + (k - 1) * (bw + 2) + 1
            y = Y(pct)
            hgt = max(Y(0) - y, 0.0)
            out.append(f'<path d="M{x:.1f},{Y(0):.1f} V{y + 4:.1f} Q{x:.1f},{y:.1f} {x + 4:.1f},{y:.1f} '
                       f'H{x + bw - 4:.1f} Q{x + bw:.1f},{y:.1f} {x + bw:.1f},{y + 4:.1f} V{Y(0):.1f} Z" '
                       f'class="mark {cls}"><title>{name} · PPO {tag}: {ok}/{n} ({pct:.0f}%)</title></path>'
                       if hgt > 4 else
                       f'<line x1="{x:.1f}" x2="{x + bw:.1f}" y1="{Y(0) - 1:.1f}" y2="{Y(0) - 1:.1f}" '
                       f'class="line {cls}"><title>{name} · PPO {tag}: {ok}/{n}</title></line>')
            out.append(text(x + bw / 2, y - 6, f'{ok}/{n}', cls='t1', anchor='middle', size=11, weight=600))
        label = name.split(' (')[0]
        out.append(text(cx, h - b + 18, label, anchor='middle', size=11))
        if '(' in name:
            out.append(text(cx, h - b + 33, '(' + name.split(' (')[1], anchor='middle', size=10))
    out.append(f'<line x1="{l}" x2="{l + pw}" y1="{Y(0):.1f}" y2="{Y(0):.1f}" class="axis"/>')
    out.append('</svg>')
    return ''.join(out)


def strip_chart(runs: list[dict], value_key: str, x_min: float, x_max: float, step: float,
                axis_label: str, unit: str, aria: str) -> str:
    """물건 · 자세별 실물 ON 실행의 정책 보정값 (점 하나 = 실행 1회)."""
    rows = []
    for r in runs:
        key = f'{r["item"]} · {r["pose"]}'
        if key not in rows:
            rows.append(key)
    w, l, r_pad, t, b, rh = 760, 150, 24, 16, 46, 24
    h = t + b + rh * len(rows)
    pw = w - l - r_pad

    def X(v):
        return l + pw * (min(max(v, x_min), x_max) - x_min) / (x_max - x_min)

    out = [svg_open(w, h, aria)]
    v = x_min
    while v <= x_max + 1e-9:
        cls = 'axis' if abs(v) < 1e-9 else 'grid'
        out.append(f'<line x1="{X(v):.1f}" x2="{X(v):.1f}" y1="{t}" y2="{t + rh * len(rows)}" class="{cls}"/>')
        out.append(text(X(v), t + rh * len(rows) + 16, f'{v:+g}' if v else '0', anchor='middle', size=11))
        v += step
    out.append(text(l + pw / 2, h - 8, axis_label, anchor='middle', size=11))
    for i, key in enumerate(rows):
        y = t + rh * (i + 0.5)
        out.append(text(l - 10, y + 4, key, anchor='end', size=12))
        same = [r for r in runs if f'{r["item"]} · {r["pose"]}' == key]
        for j, r in enumerate(same):
            val = r[value_key]
            jitter = (j - (len(same) - 1) / 2) * 5
            out.append(f'<circle cx="{X(val):.1f}" cy="{y + jitter:.1f}" r="5" class="dot s2">'
                       f'<title>{key} {r["time"]}: {val:+.2f} {unit}</title></circle>')
    out.append('</svg>')
    return ''.join(out)


# ---------------------------------------------------------------- 표
def table(head: list[str], rows: list[list], cls: str = '', raw: bool = False) -> str:
    """raw=True 면 칸 안 HTML(<code> 등)을 그대로 쓴다 (이 파일에서 직접 쓴 문자열만)."""
    out = [f'<div class="tw"><table class="{cls}"><thead><tr>']
    out += [f'<th>{esc(c)}</th>' for c in head]
    out.append('</tr></thead><tbody>')
    for row in rows:
        out.append('<tr>' + ''.join(f'<td>{c if raw or str(c).startswith("<") else esc(c)}</td>' for c in row) + '</tr>')
    out.append('</tbody></table></div>')
    return ''.join(out)


def mark(m) -> str:
    if m is None:
        return '<span class="na">미시험</span>'
    cls = {'O': 'ok', 'X': 'bad', '△': 'warn'}[m]
    word = {'O': '성공', 'X': '실패', '△': '들었음(문제)'}[m]
    return f'<span class="{cls}">{m} {word}</span>'


def pose_table() -> str:
    rows = [[a, b, mark(c), mark(d), mark(e), mark(f), g] for a, b, c, d, e, f, g in POSE_RESULTS]
    return table(['물건', '자세', '오전 OFF', '오전 ON', '오후 OFF', '오후 ON', '메모'], rows, 'small')


def policy_table(runs: list[dict]) -> str:
    rows = []
    for r in runs:
        side = '' if r['side_raw'] is None else f'{r["side_raw"]:+.1f}'
        rows.append([r['time'], r['item'], r['pose'], f'{r["deeper"]:+.2f}', f'{r["dxy"]:.1f}', side,
                     f'{r["f_off"]:.2f} → {r["f_on"]:.2f}', f'{r["f_on"] - r["f_off"]:+.2f}'])
    return table(['시각', '물건', '자세', '깊이 보정 mm (+ 더 깊게)', '수평 이동 mm', '정책 옆 출력 mm',
                  '힘 N (OFF → ON)', '힘 변화 N'], rows, 'small num')


# ---------------------------------------------------------------- 본문
CSS = """
.viz-root{color-scheme:light;--surface-1:#ffffff;--surface-2:#f6f6f4;--text-primary:#191919;
--text-secondary:#666666;--grid:#e6e6e6;--axis:#9a9a9a;--series-1:#257de0;--series-2:#f47230;
--series-3:#00b894;--ok:#0a7a20;--bad:#c62828;--warn:#9a6200;--border:#dddddd}
@media (prefers-color-scheme: dark){:root:where(:not([data-theme="light"])) .viz-root{color-scheme:dark;
--surface-1:#191919;--surface-2:#222222;--text-primary:#efefef;--text-secondary:#9c9c9c;--grid:#333333;
--axis:#777777;--series-1:#338ced;--series-2:#e76624;--series-3:#00a888;--ok:#4cc35e;--bad:#ff6b6b;
--warn:#f0b54a;--border:#3a3a3a}}
:root[data-theme="dark"] .viz-root{color-scheme:dark;--surface-1:#191919;--surface-2:#222222;
--text-primary:#efefef;--text-secondary:#9c9c9c;--grid:#333333;--axis:#777777;--series-1:#338ced;
--series-2:#e76624;--series-3:#00a888;--ok:#4cc35e;--bad:#ff6b6b;--warn:#f0b54a;--border:#3a3a3a}
body{margin:0}
.viz-root{background:var(--surface-1);color:var(--text-primary);font-family:"Pretendard","Noto Sans KR",
"Apple SD Gothic Neo",system-ui,sans-serif;line-height:1.65;font-size:15px;min-height:100vh}
main{max-width:880px;margin:0 auto;padding:40px 24px 80px}
h1{font-size:28px;line-height:1.3;margin:0 0 6px}
h2{font-size:21px;margin:48px 0 12px;padding-top:12px;border-top:1px solid var(--border)}
h3{font-size:16px;margin:28px 0 8px}
.meta{color:var(--text-secondary);font-size:13px;margin-bottom:24px}
.lead{font-size:16px}
.kpis{display:grid;grid-template-columns:repeat(auto-fit,minmax(180px,1fr));gap:12px;margin:20px 0}
.kpi{background:var(--surface-2);border-radius:10px;padding:14px 16px}
.kpi b{display:block;font-size:24px;font-variant-numeric:tabular-nums}
.kpi span{color:var(--text-secondary);font-size:13px}
figure{margin:18px 0 26px}
figcaption{color:var(--text-secondary);font-size:13px;margin-top:6px}
.legend{display:flex;gap:18px;font-size:13px;color:var(--text-secondary);margin:4px 0 6px}
.sw{display:inline-block;width:12px;height:12px;border-radius:3px;margin-right:6px;vertical-align:-1px}
.tw{overflow-x:auto;margin:12px 0 20px}
table{border-collapse:collapse;width:100%;font-size:14px}
th,td{border-bottom:1px solid var(--border);padding:7px 8px;text-align:left;vertical-align:top}
th{color:var(--text-secondary);font-weight:600;font-size:13px}
table.small{font-size:13px}
table.num td{font-variant-numeric:tabular-nums}
.ok{color:var(--ok);font-weight:600}.bad{color:var(--bad);font-weight:600}
.warn{color:var(--warn);font-weight:600}.na{color:var(--text-secondary)}
.note{background:var(--surface-2);border-left:3px solid var(--axis);padding:10px 14px;border-radius:4px;
font-size:14px;margin:14px 0}
.tag{font-size:11px;color:var(--text-secondary);border:1px solid var(--border);border-radius:4px;
padding:0 4px;margin-left:4px}
code{font-size:13px;background:var(--surface-2);padding:1px 4px;border-radius:3px}
details{margin:8px 0 18px}summary{cursor:pointer;color:var(--text-secondary);font-size:13px}
svg text.t1{fill:var(--text-primary)} svg text.t2{fill:var(--text-secondary)}
svg .grid{stroke:var(--grid);stroke-width:1} svg .axis{stroke:var(--axis);stroke-width:1}
svg .line{fill:none;stroke-width:2} svg .line.s1{stroke:var(--series-1)} svg .line.s2{stroke:var(--series-2)}
svg .line.s3{stroke:var(--series-3)}
svg .dot{stroke:var(--surface-1);stroke-width:2} svg .mark{stroke:var(--surface-1);stroke-width:1}
svg .s1.dot,svg .s1.mark{fill:var(--series-1)} svg .s2.dot,svg .s2.mark{fill:var(--series-2)}
svg .s3.dot,svg .s3.mark{fill:var(--series-3)}
svg .ref{stroke:var(--text-secondary);stroke-width:1.5;stroke-dasharray:5 4;fill:none}
svg circle:hover,svg path.mark:hover{opacity:.8}
ol li,ul li{margin:4px 0}
"""


def legend(*items) -> str:
    return '<div class="legend">' + ''.join(
        f'<span><i class="sw" style="background:var(--series-{n})"></i>{esc(name)}</span>' for n, name in items) + '</div>'


def rounded_bar(x: float, y: float, bw: float, base: float, cls: str, tip: str) -> str:
    if base - y < 4:
        return (f'<line x1="{x:.1f}" x2="{x + bw:.1f}" y1="{base - 1:.1f}" y2="{base - 1:.1f}" '
                f'class="line {cls}"><title>{esc(tip)}</title></line>')
    return (f'<path d="M{x:.1f},{base:.1f} V{y + 4:.1f} Q{x:.1f},{y:.1f} {x + 4:.1f},{y:.1f} '
            f'H{x + bw - 4:.1f} Q{x + bw:.1f},{y:.1f} {x + bw:.1f},{y + 4:.1f} V{base:.1f} Z" '
            f'class="mark {cls}"><title>{esc(tip)}</title></path>')


def attempts_chart() -> str:
    """시도별 최종 성공률: 학습 정책 vs 같은 설정의 규칙."""
    cats = [('② 파지 PPO', '다이제 1종 · 50판', 80, 100, '정책이 상수 = 튜닝'),
            ('③ 접근 RL 1차', '7종 · 매 스텝', 40, 0, '꼼수로 일찍 끝냄'),
            ('③ 커리큘럼', '3종 · 100만', 68.6, 0, '단계 0 못 넘음'),
            ('④ 일반 PPO', '3종 · 맥 50만', 61, 57.1, '규칙 수준'),
            ('⑤ 잔차 RL 1차', '3종 · v0', 61, 73, 'p = 0.008'),
            ('⑥ 잔차 RL 2차', '7종 · v1.6', 91, 94.3, 'p = 0.003')]
    w, h, l, t, b = 760, 320, 48, 26, 78
    pw, ph = w - l - 12, h - t - b
    gw = pw / len(cats)
    bw = min(34, gw * 0.3)

    def Y(v):
        return t + ph * (1 - v / 100)

    out = [svg_open(w, h, '시도별 최종 성공률, 규칙과 학습 정책')]
    for v in range(0, 101, 25):
        out.append(f'<line x1="{l}" x2="{l + pw}" y1="{Y(v):.1f}" y2="{Y(v):.1f}" class="grid"/>')
        out.append(text(l - 8, Y(v) + 4, f'{v}%', anchor='end', size=11))
    for i, (name, sub, rule, rl, note) in enumerate(cats):
        cx = l + gw * (i + 0.5)
        for k, (v, cls, tag) in enumerate(((rule, 's1', '규칙'), (rl, 's2', '학습 정책'))):
            x = cx + (k - 1) * (bw + 2) + 1
            out.append(rounded_bar(x, Y(v), bw, Y(0), cls, f'{name} {tag}: {v:g}%'))
            out.append(text(x + bw / 2, Y(v) - 6, f'{v:.0f}', cls='t1', anchor='middle', size=11, weight=600))
        out.append(text(cx, h - b + 18, name, cls='t1', anchor='middle', size=12, weight=600))
        out.append(text(cx, h - b + 34, sub, anchor='middle', size=10))
        out.append(text(cx, h - b + 49, note, anchor='middle', size=10))
    out.append(f'<line x1="{l}" x2="{l + pw}" y1="{Y(0):.1f}" y2="{Y(0):.1f}" class="axis"/>')
    out.append('</svg>')
    return ''.join(out)


def learning_curve_chart() -> str:
    """일반 PPO vs 잔차 RL 1차 학습 곡선 (같은 3종 · 같은 규칙 61%), 가로축 로그."""
    import math
    rows = read_csv('8_실패한시도_평가곡선.csv')
    series = [('③ 일반 PPO', 's3', '일반 PPO (처음부터, 매 스텝 결정)'),
              ('④ 잔차 RL 1차', 's2', '잔차 RL 1차 (판마다 보정 1번)'),
              ('② 커리큘럼', 's1', '커리큘럼 PPO')]
    w, h, l, r, t, b = 760, 320, 48, 210, 20, 48
    pw, ph = w - l - r, h - t - b
    x0, x1 = math.log10(1000), math.log10(1.2e6)

    def X(v):
        return l + pw * (math.log10(v) - x0) / (x1 - x0)

    def Y(v):
        return t + ph * (1 - v / 100)

    out = [svg_open(w, h, '일반 PPO와 잔차 RL 학습 곡선')]
    for v in range(0, 101, 25):
        out.append(f'<line x1="{l}" x2="{l + pw}" y1="{Y(v):.1f}" y2="{Y(v):.1f}" class="grid"/>')
        out.append(text(l - 8, Y(v) + 4, f'{v}%', anchor='end', size=11))
    for v, lab in ((1e3, '1천'), (1e4, '1만'), (1e5, '10만'), (1e6, '100만')):
        out.append(f'<line x1="{X(v):.1f}" x2="{X(v):.1f}" y1="{t}" y2="{t + ph}" class="grid"/>')
        out.append(text(X(v), t + ph + 16, lab, anchor='middle', size=11))
    out.append(text(l + pw / 2, h - 6, '학습량 (결정 수, 로그 눈금)', anchor='middle', size=11))
    out.append(f'<line x1="{l}" x2="{l + pw}" y1="{Y(61):.1f}" y2="{Y(61):.1f}" class="ref"/>')
    out.append(text(l + pw + 8, Y(61) + 4, '같은 3종 규칙 v0 61%', size=11))
    for key, cls, name in series:
        pts = [(float(rw['학습량']), float(rw['평가 성공률 %'])) for rw in rows if rw['시도'].startswith(key)]
        d = ' '.join(f'{"M" if i == 0 else "L"}{X(a):.1f},{Y(v):.1f}' for i, (a, v) in enumerate(pts))
        out.append(f'<path d="{d}" class="line {cls}"/>')
        for a, v in pts:
            out.append(f'<circle cx="{X(a):.1f}" cy="{Y(v):.1f}" r="4" class="dot {cls}">'
                       f'<title>{name}: {a:,.0f} 결정 · {v:.0f}%</title></circle>')
        a, v = pts[-1]
        out.append(text(X(a) + 8, Y(v) + (4 if v > 0 else -6), name.split(' (')[0], cls='t1', size=12, weight=600))
    out.append('</svg>')
    return ''.join(out)


def build() -> str:
    runs = real_on_runs()
    off_ok, off_n = count(4)
    on_ok, on_n = count(5)
    lower_force = sum(1 for r in runs if r['f_on'] < r['f_off'] - 0.05)
    sim_rows = read_csv('2_물건자세별_성공률.csv')
    diget_lying = next(r for r in sim_rows if r['물건'] == '다이제' and r['자세'] == '누움')
    paired = read_csv('4_짝비교_2x2.csv')

    p = [f'<!doctype html><html lang="ko"><head><meta charset="utf-8">'
         f'<meta name="viewport" content="width=device-width,initial-scale=1">'
         f'<title>잡기 학습 시도 전체 기록: 모방학습 → PPO → 잔차 RL → 실물</title><style>{CSS}</style></head>'
         f'<body><div class="viz-root"><main>']

    # ---------------- 머리말
    p.append(f"""
<h1>잡기 학습 시도 전체 기록: 모방학습 → PPO → 잔차 RL → 실물</h1>
<div class="meta">제어 파트 (⑤) · 2026-11-30 ~ 12-04 · 근거: history/history_제어 기록, 2026-12-03 RL 종합 문서, 12-04 실물 실행 로그<br>
근거 표시: <span class="tag">확인됨</span> 로그 · DB · 코드로 확인 &nbsp; <span class="tag">관찰</span> 사용자가 눈으로 본 결과 &nbsp; <span class="tag">추정</span> 해석</div>
<p class="lead">두산 M0609 + RG2 로 과자 7종을 잡는 동작에 학습을 넣으려고 5일 동안 6가지 방식을 시도했다.
모방학습과 처음부터 배우는 강화학습은 규칙을 넘지 못했고, <b>규칙 위에 보정값만 배우는 잔차 RL</b>이 시뮬에서 처음으로 규칙을 넘었다 (91% → 94%).
실물에서는 시뮬과 실물의 차이를 규칙 파라미터로 고친 규칙(PPO OFF)만으로 충분했고, 정책 보정은 이득이 없었다. <b>시연은 PPO OFF 로 했고 모두 성공했다.</b></p>
<div class="kpis">
<div class="kpi"><b>6가지</b><span>시도한 학습 방식 (모방학습 1 · 처음부터 RL 4 · 잔차 RL 2차까지)</span></div>
<div class="kpi"><b>91% → 94%</b><span>시뮬 300판: 규칙 v1.6 → 잔차 RL 2차 (p = 0.003)</span></div>
<div class="kpi"><b>{off_ok}/{off_n}</b><span>실물 PPO OFF 성공 자세 (수정 후)</span></div>
<div class="kpi"><b>{on_ok}/{on_n}</b><span>실물 PPO ON 성공 자세 (수정 후, △ 1 포함)</span></div>
</div>
<div class="note"><b>보고서용 요약 (제안)</b><br>
모방학습(ACT)과 처음부터 배우는 PPO 는 규칙 기반 잡기를 넘지 못했다. 규칙이 동작을 실행하고 정책은 보정값만 고르는 잔차 RL 로 바꾸자 시뮬에서 규칙보다 좋아졌다 (3종 61 → 73%, 7종 91 → 94%, p = 0.003).
다만 성공률 상승의 대부분은 시뮬을 실물에 맞춘 규칙 개선에서 나왔고, 실물에서는 시뮬에 없던 요소(손끝 길이, 무게중심, 쥐는 힘)를 규칙으로 보정한 뒤 규칙만으로 {off_ok}/{off_n} 자세를 잡았다.</div>
""")
    p.append('<h2>전체 흐름</h2><p>막대 = 각 시도가 끝났을 때 평가 성공률. 파란 막대는 <b>같은 조건의 규칙</b>이다. 규칙이 시도마다 다른 것은 물건 수 · 시뮬 버전이 달라서다.</p>')
    p.append('<figure>' + legend((1, '같은 조건의 규칙'), (2, '학습 정책')) + attempts_chart() +
             '<figcaption>그림 1. 번호 = 아래 시도 번호. ②의 100% 는 정책이 매번 같은 숫자만 내는 "튜닝"이었다. ③ · ④ 처음부터 배우는 방식은 0% 이거나 규칙 아래에서 멈췄다. '
             '⑤ · ⑥ 잔차 RL 만 규칙을 넘었다. 시도 ① 모방학습(ACT)은 잡기 자체를 못 해 막대에서 뺐다.</figcaption></figure>')

    # ---------------- 1. 모방학습
    p.append("""
<h2>1. 시도 ①: 모방학습 (ACT) · 11-30</h2>
<h3>왜</h3>
<p>규칙 기반 잡기는 물건 · 자세마다 사람이 높이 · 폭 · 힘을 정해야 한다. 사람의 시연을 따라 하는 정책이면 이 작업이 줄 것으로 봤다.
조사(논문 17편, LeRobot)에서는 "기존 두산 <code>movel</code> 동작 위에 작은 보정값을 배우는 방식"이 3~4일 안에 현실적이라는 결론이 나왔지만, 팀원이 만든 오레오 ACT 모델이 있어 먼저 실행해 봤다.</p>
<h3>설정</h3>
""")
    p.append(table(['항목', '값'], [
        ['모델', 'LeRobot ACT (ResNet18, chunk 100), 3,000 스텝 학습'],
        ['시연 데이터', '오레오 집기 5회, 손으로 직접 교시, 2,801 프레임, 15 fps'],
        ['입력', '손목 RGB 240×320 + 로봇 상태 7개 (TCP · yaw · 그리퍼 폭)'],
        ['출력', 'TCP 목표 위치 + 쥐기 신호 (15 Hz, 10 행동마다 다시 추론)'],
        ['시험 환경', 'MuJoCo 에 같은 시작 자세 · 손목 카메라 시야각(43.2°)을 맞춰 실행. 실물에는 명령 안 보냄'],
    ], 'small'))
    p.append("""
<h3>결과: 실패</h3>
<ul>
<li>로봇이 오레오 앞까지 가다가 멈추고 잡지 못함 <span class="tag">관찰</span></li>
<li>쥐기 출력이 0.49 → 0.35 → 0.25 로 내려가 닫기 기준 0.6 을 한 번도 넘지 않음 → 그리퍼가 열린 채 멈춤 <span class="tag">확인됨</span></li>
<li>Gazebo 로 옮겨 실행했을 때는 실시간 비율 2% (소프트웨어 렌더링)라 학습 · 평가에 쓸 수 없었음 <span class="tag">확인됨</span></li>
</ul>
<h3>배운 점</h3>
<ul>
<li>시연 5회는 너무 적고, 시뮬 화면(무늬 없는 파란 상자)과 실물 시연 영상이 달라 정책이 물건을 알아보지 못했다 <span class="tag">추정</span>.</li>
<li>모델 입력에 "어디에 놓을지(계획 좌표)"가 없어 포장 작업 전체에 쓰기 어렵다.</li>
<li>→ 시연 없이 시뮬 안에서 직접 시행착오로 배우는 <b>강화학습</b>으로 방향을 바꿈.</li>
</ul>
""")

    # ---------------- 2. PPO 시도들
    p.append("""
<h2>2. 시도 ②~④: 처음부터 배우는 강화학습 (PPO) · 12-01 ~ 12-02</h2>
<h3>2.1 시도 ② 파지 PPO (다이제 1종)</h3>
<p><b>설정</b>: 서 있는 다이제를 잡을 때 깊이 · 쥐는 폭 · 힘 3개를 PPO 가 고른다. 성공 = 들고 2초 유지. 규칙(깊이 0.5H, 폭 D−2, 10 N) 80% (50판).</p>
<p><b>결과</b>: 3,000 결정에서 평가 100%, 평균 보상 12.9 (규칙 10.7) <span class="tag">확인됨</span>.
그런데 정책은 매번 같은 값(깊이 0.62H · 폭 D−6 · 11.4 N)만 냈다. 관측이 매 판 같았기 때문이다.
→ 이것은 학습이 아니라 <b>파라미터 튜닝</b>이다. 물건 · 자세 · 측정 오차가 바뀌어야 정책이 "상황에 따라" 배울 수 있다.</p>
<h3>2.2 시도 ③ 접근 RL 1차 (7종, 매 스텝 결정)</h3>
<p><b>설정</b>: 관측 37칸 (실물에서 얻을 수 있는 값만), 행동 7개 (이동 · 회전 · 기울기 ±30° · 닫기)를 매 스텝 결정. 물건 7종 × 안정 자세.
성공 = 들고 2초 → 100 mm 옮기며 30° 회전 → 손안 기울기 ≤ 5°, 미끄러짐 ≤ 3 mm. 규칙 40%.</p>
<p><b>결과</b>: 약 20만 결정까지 <b>0%</b>. 정책이 손목을 한계까지 돌려 "도달 불가"로 판을 일찍 끝내는 <b>꼼수</b>를 찾았다 (버티는 것보다 벌점이 적었음) <span class="tag">확인됨</span>.</p>
<h3>2.3 시도 ③ 접근 RL 2차 + 커리큘럼 (3종)</h3>
<p><b>바꾼 것</b>: 물건 3종, 규칙이 물건 위 80 mm 까지 데려다줌, 정책은 옆 · 높이 · 기울기만, 울타리 ±30 mm, 시작 높이 3단계 커리큘럼 (가까이서 시작해 성공하면 멀리).</p>
<p><b>결과</b>: 100만 결정 동안 <b>0%</b> (규칙 69%), 첫 단계를 못 넘었다. 이 과정에서 시뮬 버그(누운 둥근 물건이 혼자 굴러가 "밀었다"로 판정)를 찾아 고쳤다.</p>
<h3>2.4 시도 ④ 일반 PPO (맥, 3종)</h3>
<p>같은 문제를 맥북 M5 에서 50만 결정 (약 3시간) 학습 → <b>57~61%</b> = 규칙 61% 와 같은 수준 <span class="tag">확인됨</span>.</p>
""")
    hacks = [
        ['접근 RL 1차', '손목을 한계까지 돌려 "도달 불가"로 일찍 끝냄', '일찍 끝나는 실패를 −5 로, yaw 회전은 규칙이 맡음'],
        ['접근 RL 2차', '아무것도 안 하고 시간 초과까지 버팀', '시작 높이 커리큘럼, 시간 초과 벌점'],
        ['커리큘럼', '물건을 손가락 아닌 곳으로 밀어도 "안 밀었다"로 판정되는 허점', '손끝이 닿을 때만 밀침을 봐줌'],
        ['일반 PPO', '공중에서 닫아 빨리 끝냄', '빈손 닫기 −5'],
        ['잔차 1차 → 2차', '성공/불안정 두 결과만으로는 "덜 미끄러지게"를 못 배움', '미끄러짐 mm 당 −1'],
    ]
    p.append('<h3>2.5 정책이 찾은 꼼수 (reward hacking)와 막은 방법</h3>')
    p.append(table(['시도', '꼼수', '막은 방법'], hacks, 'small'))
    p.append('<div class="note"><b>정리</b>: 처음부터 동작 전체를 배우게 하면, 긴 동작 순서 · 끝에만 오는 성공 신호 · 많은 접촉 때문에 정해진 시간(약 2일) 안에 규칙을 넘지 못했다. '
             '그래서 <b>규칙이 동작을 하고, 정책은 규칙이 틀리는 만큼만 고치게</b> 바꿨다 → 잔차 RL.</div>')

    # ---------------- 3. 잔차 RL vs PPO
    p.append('<h2>3. 시도 ⑤: 잔차 RL 1차와 PPO 비교 · 12-02</h2>')
    p.append(table(['', '일반 PPO (처음부터)', '잔차 RL'], [
        ['정책이 하는 일', '매 스텝 이동 · 기울기 · 닫기 결정 (한 판에 수십 번)', '판 시작에 보정값 4개를 한 번 고름'],
        ['동작 실행', '정책', '규칙 (사람이 만든 잡기 계산) + 보정'],
        ['행동', '7개 (매 스텝)', '깊이 −5~+10 mm · 옆 ±5 mm · 기울기 ±10° · 힘 40~100%'],
        ['관측', '37칸 (같음)', '37칸 (같음)'],
        ['안전', '정책이 이상한 곳으로 갈 수 있음', '규칙 경로 + 안전 검사를 그대로 통과해야 움직임'],
        ['학습량', '50만 결정 (맥, 약 3시간)', '약 9,500판 (노트북)'],
        ['결과 (같은 3종 · 같은 100판)', '61%', '<b>73%</b>'],
    ], 'small', raw=True))
    p.append('<figure>' + legend((3, '일반 PPO'), (2, '잔차 RL 1차'), (1, '커리큘럼 PPO')) + learning_curve_chart() +
             '<figcaption>그림 2. 같은 3종 · 같은 평가 100판 (잔차 RL 은 한 판에 결정 1번이라 결정 수 = 판 수). 일반 PPO 는 50만 결정을 배워도 규칙(점선 61%) 아래였고, 커리큘럼은 100만 결정 동안 0% 였다 (커리큘럼은 평가 설정이 달라 그때 규칙은 69%). '
             '잔차 RL 은 2,000판 만에 73% 로 규칙을 넘고 그 뒤로는 거의 그대로였다.</figcaption></figure>')
    p.append(table(['짝 비교 (같은 판끼리, McNemar 정확 검정)', '좋아짐 : 나빠짐', 'p'], [
        ['잔차 RL 1차 vs 규칙 v0 (61%)', '15 : 3', '0.008'],
        ['잔차 RL 1차 vs 일반 PPO (61%)', '16 : 4', '0.012'],
        ['잔차 RL 1차 (73%) vs "+10 mm 넣은 규칙" (71%)', '5 : 3', '0.73 (차이 없음)'],
    ], 'small'))
    p.append('<div class="note"><b>중요한 발견</b>: 잔차 RL 1차가 배운 것은 "누운 둥근 물건을 10 mm 더 깊게"였다. 확인해 보니 이것은 시뮬 규칙에 <b>빠져 있던 손끝 길이 보정</b>이었다 '
             '(RG2 는 벌릴수록 손끝이 올라감, 실물 코드에는 이미 있음). 이 보정만 규칙에 넣으면 규칙도 71% 가 되어 RL 과 차이가 없었다 (p = 0.73). '
             '→ RL 이 규칙의 빈틈을 찾아 줬고, 이것이 다음 단계(시뮬을 실물에 맞추기)로 이어졌다.</div>')

    # ---------------- 4. 베이스라인
    p.append("""
<h2>4. 베이스라인(기준선) 설정 · 12-02 ~ 12-03</h2>
<h3>왜 필요했나</h3>
<p>처음에는 시도마다 규칙과 평가 조건이 조금씩 달라 숫자를 비교할 수 없었다. 그래서 "정책이 규칙보다 좋다"를 말하려면 같은 기준이 필요했다.</p>
<h3>비교 규칙</h3>
<ol>
<li><b>같은 seed 판</b>: 규칙과 정책을 같은 물건 · 자세 · 위치 · 무작위 값의 판(3종 100판, 7종 300판)에서 돌려 판끼리 짝지어 비교한다.</li>
<li><b>짝 비교 검정</b>: McNemar 정확 검정 (같은 판에서 결과가 갈린 판만 센다).</li>
<li><b>버전 고정</b>: 시뮬을 바꾸면 버전을 올리고(v0 → v1.6), <b>같은 버전끼리만</b> 비교한다.</li>
<li><b>v0 정의</b>: 팀원 잡기 방식(DB 높이, 벌림 = DB 쥐는 폭 + 20), 누운 둥근 물건은 단면 중심 높이, 닫기 목표 = 그 높이의 폭 − 2 mm.</li>
</ol>
<h3>시뮬을 실물에 맞추며 올린 버전</h3>
""")
    versions = [[r['버전'], r['바꾼 것'], r['3종 (100판)'], r['7종 (300판)'] or '—'] for r in read_csv('1_기준선_버전별_성공률.csv')]
    p.append(table(['버전', '바꾼 것', '규칙 3종', '규칙 7종'], versions, 'small'))
    p.append('<figure>' + legend((1, '규칙 3종 (100판)'), (3, '규칙 7종 (300판)'), (2, 'RL 정책')) + sim_baseline_chart() +
             '<figcaption>그림 3. 시뮬을 실물에 맞출 때마다 규칙이 올랐다 (3종 61 → 84%, 7종 80 → 91%). RL 점은 그 버전의 규칙과 비교한다. '
             'v1.6 은 카메라 화면 끝에 잘리는 배치를 평가에서 뺐기 때문에 v1.5 → v1.6 상승 일부는 어려운 배치가 빠진 영향이다.</figcaption></figure>')

    # ---------------- 5. 베이스라인 vs 잔차 RL 2차
    p.append("""
<h2>5. 시도 ⑥: 베이스라인 v1.6 과 잔차 RL 2차 비교 · 12-03</h2>
<h3>1차에서 바꾼 것</h3>
""")
    design = [[r['구분'], r['1차 (12-02, 3종, v0)'], r['2차 (12-03, 7종, v1.6)'], r['바꾼 이유']]
              for r in read_csv('6b_잔차RL_1차2차_설계.csv')]
    p.append(table(['구분', '1차 (12-02, 3종, v0)', '2차 (12-03, 7종, v1.6)', '바꾼 이유'], design, 'small'))
    p.append('<h3>결과: 300판 짝 비교</h3>')
    p.append(table(['', '정책 성공', '정책 실패'], [[r[''], r['정책 성공'], r['정책 실패']] for r in paired]))
    p.append('<p>규칙 v1.6 <b>272/300 (91%)</b> → 잔차 RL 2차 <b>283/300 (94%)</b>. 결과가 갈린 13판 중 12판이 정책 쪽 성공, p = 0.003 <span class="tag">확인됨</span>.</p>')
    pose_rows = [[r['물건'], r['자세'], r['판 수'], r['규칙 성공'], r['정책 성공'],
                  (f'+{r["차이"]}' if int(r['차이']) > 0 else r['차이'])] for r in sim_rows]
    p.append('<details><summary>물건 · 자세별 (300판)</summary>' +
             table(['물건', '자세', '판 수', '규칙 성공', '정책 성공', '차이'], pose_rows, 'small num') + '</details>')
    causes = [[r['원인'], r['규칙 v1.6'], r['잔차 RL 2차']] for r in read_csv('3_실패원인.csv')]
    p.append('<h3>실패 원인 (28 → 17)</h3>' + table(['원인', '규칙 v1.6', '잔차 RL 2차'], causes, 'small num'))
    p.append('<p>정책이 주로 고친 것은 <b>깊이</b>였다: 세운 · 옆으로 선 물건을 14~20 mm 더 깊게 쥐었다 (빼빼로 · 초코송이 세움은 시뮬 상한 +20 mm 에 닿음). '
             '남은 실패는 대부분 흔든 뒤 미끄러짐이고, 그중 8판이 세운 오레오(키 222 mm)다.</p>')
    p.append('<div class="note"><b>정직하게 쓸 점</b>: RL 의 이득은 +3%p 로 작다. 성공률 상승의 대부분(규칙 61 → 91%)은 시뮬을 실물에 맞춘 규칙 개선에서 나왔다. 학습은 seed 1회다.</div>')

    # ---------------- 6. 실물
    p.append(f"""
<h2>6. 실물 적용 · 12-03 ~ 12-04</h2>
<p>정책을 실물 <code>pick_test</code> 에 연결했다: 손목 카메라로 잰 값으로 관측 37칸을 만들고, 정책 보정을 실물 한도(깊이 ±10 mm 등)로 자른 뒤 안전 검사를 통과해야 움직인다.
명령 <code>pick_test -p pose:=auto -p residual:=off|on</code>. 자세마다 OFF(규칙만)를 먼저, 같은 배치에서 ON(규칙 + 정책)을 실행했다. 시도 횟수는 자세마다 1~3회다.</p>
<h3>6.1 수정 전후 성공 비율</h3>
<figure>{legend((1, 'PPO OFF (규칙만)'), (2, 'PPO ON (규칙 + 정책)'))}{grouped_bar_chart()}
<figcaption>그림 4. 자세 단위 성공 비율 <span class="tag">관찰</span>. 오전에는 OFF · ON 모두 눕힌 다이제 · 초코픽 · 초코비에서 실패했다.
원인을 규칙 파라미터로 고친 뒤(6.3) 오후에는 OFF {off_ok}/{off_n}, ON {on_ok}/{on_n}. 오후 수치에는 오전 결과를 그대로 쓴 자세(오레오 · 마이쮸 · 초코송이)가 들어 있다.</figcaption></figure>
<details open><summary>자세별 표</summary>{pose_table()}</details>
<div class="note"><b>시뮬과 실물이 갈린 곳</b>: 시뮬에서 눕힌 다이제는 규칙 {diget_lying['규칙 성공']}/{diget_lying['판 수']}, 정책 {diget_lying['정책 성공']}/{diget_lying['판 수']} 로 이미 다 성공했다.
그래서 정책이 배울 신호가 없었고, 실물 실패(손끝 높이 · 힘)는 정책이 고칠 수 없었다.</div>
<h3>6.2 실물에서 정책이 낸 보정값</h3>
<p>PPO ON 실행 {len(runs)}회. 점 하나 = 실행 1회 <span class="tag">확인됨</span> (ROS 로그 <code>[잔차 RL on]</code> 줄).</p>
<figure>{strip_chart(runs, 'deeper', -6, 12, 2, '깊이 보정 (mm, + = 규칙보다 더 깊게)', 'mm', '실물 ON 실행의 깊이 보정')}
<figcaption>그림 5. 깊이 보정. 초코송이 · 빼빼로의 옆면 · 세움(끝면)은 실물 상한 +10 mm 까지 더 깊게 잡으려 했다 (시뮬에서도 상한에 닿았던 값).
빼빼로 눕힘(넓은면)은 2.7 mm 더 얕게 → 높이 25 mm 인 얇은 물건이라 너무 위에서 멈춤.</figcaption></figure>
<figure>{strip_chart(runs, 'f_on', 4, 10, 1, '정책이 정한 쥐는 힘 (N)', 'N', '실물 ON 실행의 쥐는 힘')}
<figcaption>그림 6. 정책이 정한 쥐는 힘. {lower_force}/{len(runs)} 회에서 규칙보다 낮췄다 (최대 −1.3 N). 실물 실패의 상당수는 힘 부족이었는데 정책은 반대 방향으로 갔다.
시뮬에는 세게 쥐면 벌점(−0.1/N)이 있고, 시뮬 물체는 찌그러지지 않으며 마찰이 실물과 다르기 때문으로 본다 <span class="tag">추정</span>.</figcaption></figure>
<div class="note"><b>정정 (코드 버그)</b>: 눕힌 초코픽 ON 에서 잡는 자리가 OFF 보다 긴 축으로 약 25 mm 더 옮겨졌다 (12:09 · 12:34 · 13:53).
정책의 옆 출력은 −0.7 mm 뿐이다. 원인은 ON 경로(<code>pick_residual.apply_advice → pose_task</code>)가 이미 무게중심 쪽으로 25 mm 옮긴 OFF 계획에 같은 이동을 한 번 더 더한 것이다 <span class="tag">확인됨</span>.
무게중심 이동을 넣기 전(10:30)에는 수평 이동이 0.7 mm 였다. 정책 탓이 아니므로 고쳐야 한다.</div>
<details><summary>보정값 표</summary>{policy_table(runs)}</details>
""")
    fixes = [
        ['다이제 눕힘', '들 때 미끄러짐 (OFF) · 떴다 떨어짐 (ON)',
         '깊이 상한 30 mm 에 잘려 중심 위를 쥠. 또 코드는 손끝 <b>끝</b>을 원통 중심 높이에 맞춤 → 평평한 패드가 아래 모서리로만 걸림',
         '깊이 상한 40 mm → 품목 설정 <code>lying_depth_mm: 50</code>. 안전 검사를 통과하는 가장 깊은 값 사용 (실제 45~47 mm)', 'O / O'],
        ['초코픽 눕힘', '들 때 기울어짐', '무게중심이 넓은 쪽으로 치우침 (사용자: +20~30 mm)',
         '근접 촬영으로 두 끝의 윗면 높이를 비교해 넓은 쪽 판단 → 넓은 쪽으로 25 mm 옮겨 잡기', 'O / △'],
        ['초코비 눕힘 (30° 기울여)', '손가락이 꼭짓점 근처를 쥠, 불안',
         '손끝 길이 오차 여유 14 mm (설정 206, 자 220) + 작업대 5 mm 때문에 깊이 31 mm = 중심보다 9 mm 얕음',
         '여유 14 → 5 mm (<code>gripper.tip_length_allowance_mm</code>, 사용자가 간격 확인), 목표 50 → 실제 41 mm', 'O / O'],
        ['초코비 눕힘', '<code>OUT_OF_REACH</code> 계획 거절 (6회)',
         '30° 기울이면 손목이 베이스 바깥(−Y)으로 나가 팔 높이 한도 초과 (손끝 r 649 → 손목 r ≈ 710)',
         '물건을 x ≈ 600, y −100 ~ −120 에 배치. 근본 해결(−30° 선택)은 보류', '배치로 피함'],
        ['다이제 · 초코픽 · 초코비', '힘이 약해 들 때 떨어짐', '시뮬 기본 힘 7.9 / 5.1 N 이 실물에 약함',
         '+1 N (<code>pose_grip_force_n</code>: 8.9 / 6.1 / 6.1 N)', ''],
        ['RG2 (초코비 기울여 쥐기)', '<code>RG2 가 3.0 초 안에 멈추지 않음</code> (2회)', '기울여 쥐면 움직임 비트가 늦게 꺼짐',
         '대기 5초 + 시간 초과여도 잡힘 비트가 켜져 있으면 경고 후 계속', ''],
        ['오레오 세움', '계획 거절', '키 222 mm → 접근점 240.6 mm, 이 거리(631 mm)의 팔 높이 한도 234.7 mm',
         '미해결 (자세별 깊이 · 감속 높이 보정 보류)', 'X / X'],
    ]
    p.append('<h3>6.3 실물 실패 원인과 보정</h3><p>모두 <b>규칙 파라미터</b>로 고쳤다. 정책 재학습은 하지 않았다 (시연 일정, 그리고 깊이 상한처럼 정책이 넘을 수 없는 코드 제한이 원인이었음).</p>')
    p.append(table(['품목 · 자세', '증상', '원인', '보정', '결과 OFF / ON'], fixes, 'small', raw=True))

    # ---------------- 7. 해석 · 개선 · 한계
    p.append("""
<h2>7. 결론: 시연은 PPO OFF (규칙만)</h2>
<p>시연(12-04)은 실물에 맞게 보정한 규칙(PPO OFF)으로 했고 모두 성공했다 <span class="tag">관찰</span>.
시뮬에서 잔차 강화학습은 규칙(91%)보다 높은 94%를 냈지만(p = 0.003), 실물에서는 시뮬과 실물의 차이 때문에 이득이 없었다.</p>

<h2>8. 아쉬운 점 (설계에서 놓친 것)</h2>
<ol>
<li><b>시뮬과 실물의 차이를 늦게 맞췄다.</b> 손끝 길이 · 무게중심 · 실제로 필요한 쥐는 힘을 처음에 재지 않았다. 실물 실패(눕힌 다이제 · 초코픽 · 초코비)는 모두 이 세 가지였고, 정책은 시뮬에서 본 적 없는 차이를 고칠 수 없었다. 시뮬에서 눕힌 다이제는 이미 100% 성공이라 배울 신호도 없었다.</li>
<li><b>보상이 실물과 반대 방향을 가르쳤다.</b> 세게 쥐면 벌점(−0.1/N)이 있었고 시뮬 물체는 찌그러지지 않았다. 그래서 정책은 실물에서 26회 중 19회 힘을 낮췄는데, 실물 실패의 상당수는 힘 부족이었다. 얇은 빼빼로는 더 얕게 잡아 실패했다.</li>
<li><b>성공 기준이 실물 실패 유형과 달랐다.</b> 시뮬은 "흔든 뒤 미끄러짐"을 봤지만 실물 실패는 "들 때 기울어짐 · 떨어짐"이었다.</li>
<li><b>처음부터 배우는 방식에 시간을 썼다.</b> 모방학습과 PPO 4가지 시도(①~④)에 약 2일을 썼고 모두 규칙을 넘지 못했다. 조사 결론(11-30)도 처음부터 "기존 동작 위 작은 보정"이었다.</li>
<li><b>RL 이득이 작고 검증이 약하다.</b> 시뮬 이득은 +3%p 이고 대부분의 상승은 시뮬 정렬로 좋아진 규칙에서 나왔다. 학습은 seed 1회, 실물은 자세마다 1~3회라 통계적으로 비교할 수 없었다.</li>
<li><b>실물 연결 코드에 버그가 있었다.</b> ON 경로가 무게중심 이동을 두 번 더해 초코픽을 50 mm 옮겨 잡았다 (6.2 정정, 수정 완료 · 실물 미확인).</li>
</ol>

<h2>9. 개선할 점</h2>
<ol>
<li><b>실측 먼저</b>: 손끝 · 패드 길이, 품목별 찌그러지는 힘, 무게중심을 재서 시뮬에 넣고 다시 학습한다.</li>
<li><b>보상 수정</b>: 힘 벌점 대신 "찌그러짐 한계를 넘으면 벌점", 들 때 기울기에도 벌점을 준다.</li>
<li><b>실물 안전 필터</b> (모든 품목 공통): 높이 40 mm 이하 얇은 물건은 더 얕게 가는 보정 금지, 쥐는 힘은 규칙값 아래로 금지. 정책이 실물을 모르는 방향만 막는다.</li>
<li><b>실물 데이터로 미세 조정</b>: 실물 실행 기록(관측 37칸 + 성공 여부)으로 정책을 조금 더 학습하거나 보정 범위를 실물에 맞게 줄인다.</li>
<li><b>평가 강화</b>: 학습 seed 여러 개, 실물은 같은 배치에서 OFF / ON 을 번갈아 자세마다 5회 이상. 성공 기준(들고 2초 유지 등)을 RG2 잡힘 비트와 폭으로 자동 기록.</li>
<li><b>처음부터 잔차 구조로</b>: 규칙을 먼저 실물에 맞추고, 그 위에 보정만 배우게 하면 처음 이틀을 아낄 수 있었다.</li>
<li><b>도달 범위를 배치에 반영</b>: 세운 오레오 · 기울인 초코비는 팔 높이 한도에 걸렸다. 놓는 영역을 미리 정하거나 기울기 방향(±30°)을 고르게 한다.</li>
</ol>

<h2>10. 잘한 점</h2>
<ul>
<li><b>RL 이 규칙의 빈틈을 찾았다.</b> 잔차 RL 1차가 배운 "누운 둥근 물건 10 mm 더 깊게"는 시뮬 규칙에 빠져 있던 손끝 길이 보정이었다. 이 발견이 시뮬 정렬(v1 ~ v1.6)로 이어져 규칙이 61 → 91% 가 됐다.</li>
<li><b>안전한 구조.</b> 정책은 보정값만 고르고 동작은 규칙이 실행해, 실물에서 정책을 켰을 때도 도달 · 작업대 충돌 · 벌림 폭 안전 검사를 그대로 거쳤다. 실물 ON 실행에서 정책 때문에 위험한 동작은 없었다.</li>
<li><b>공정한 비교.</b> 같은 seed 판 짝 비교 · McNemar 검정 · 시뮬 버전 고정으로 "RL 이 정말 좋아졌는지"를 숫자로 말할 수 있게 했다.</li>
<li><b>꼼수 대응.</b> 정책이 찾은 5가지 보상 꼼수를 발견하고 막았다 (2.5).</li>
</ul>

<h2>11. 한계</h2>
<ul>
<li>시뮬 결과는 학습 seed 1회, 강체 시뮬(찌그러짐 없음)이다.</li>
<li>실물 성공 판정은 사람이 눈으로 본 결과이고, 자세마다 1~3회다. 오후 수치 중 오레오 · 마이쮸 · 초코송이는 오전 결과를 그대로 썼다.</li>
<li>실물 손끝 길이 · 패드 길이 · 찌그러지는 힘은 아직 재지 않았다.</li>
<li>모방학습은 팀원 모델 1개(시연 5회)로만 시험했다.</li>
</ul>
<h2>자료 위치</h2>
<ul>
<li>시뮬 표 · 그림 · 모델: <code>history/history_제어/2026-12-03_RL종합/</code></li>
<li>단계별 기록: <code>history/history_제어/2026-11-30_*</code> (모방학습) · <code>2026-12-01_*</code> (PPO) · <code>2026-12-02_*</code> (잔차 RL 1차 · 기준선) · <code>2026-12-03_*</code> (2차 · 실물 연결)</li>
<li>실물 실행 기록: <code>history/history_제어/일일정리/run_log/2026-12-04.log</code>, 사진 <code>run_log/scan/</code></li>
<li>이 문서 만들기: <code>history/history_제어/2026-12-04_RL실물결과/만들기/</code> (<code>parse_runs.py</code> → <code>runs.json</code> → <code>make_report.py</code>)</li>
</ul>
</main></div></body></html>
""")
    return ''.join(p)


if __name__ == '__main__':
    OUT.write_text(build(), encoding='utf-8')
    print(OUT)
