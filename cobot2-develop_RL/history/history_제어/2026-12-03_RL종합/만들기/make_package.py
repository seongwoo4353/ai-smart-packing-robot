"""팀원 전달용 zip 만들기: 문서(md · html) + 그림 + 표 + 모델 + 기준선 + 코드 + 근거 기록.

실행: python3 make_package.py   (먼저 make_figures.py · make_photo_figures.py 실행)
출력: ~/RL종합_2026-12-03.zip  (묶기 전 폴더는 이 스크립트가 만든 임시 폴더, 끝나면 지움)
"""

from __future__ import annotations

import base64
import csv
import html
import re
import shutil
import sqlite3
import tempfile
from pathlib import Path

REPO = Path(__file__).resolve().parents[4]
SOURCE = Path(__file__).resolve().parents[1]
PACKAGE_NAME = "RL종합_2026-12-03"
ZIP_PATH = Path.home() / f"{PACKAGE_NAME}.zip"

MAC = REPO / "cobot2_mac_results_2026-12-03"
MAC_DB = MAC / "cobot2_rl_runs/rl_results_mac.sqlite"
LAPTOP_DB = Path.home() / "cobot2_rl_runs/rl_results.sqlite"
RESIDUAL2_RUN = MAC / "cobot2_rl_runs/2026-12-03_0023_residual7"
SIM = REPO / "ws/src/cobot2_sim"
RULE_RUN, POLICY_RUN, FIRST_SEED = "2026-12-02_2312_rule_residual7", "2026-12-03_0109_policy_residual7", 100000

CORE_CODE = ("cobot2_sim/gym_residual.py", "cobot2_sim/approach_reward.py", "cobot2_sim/approach_config.py",
             "cobot2_sim/approach_observation.py", "cobot2_sim/approach_rule.py",
             "tools/train_residual_ppo.py", "tools/play_residual_policy.py")
HISTORY = REPO / "history/history_제어"
EVIDENCE = (
    HISTORY / "2026-11-30_2343_오레오-ACT-실행실패진단.md",
    HISTORY / "2026-12-01_1527_파지RL결과분석-단계설계-이어학습.md",
    HISTORY / "2026-12-01_2053_접근RL-1차결과분석-2차설계-3종-시작자세-울타리.md",
    HISTORY / "2026-12-02_0612_커리큘럼학습결과-누운다이제구름-시뮬수정.md",
    HISTORY / "2026-12-02_1052_잔차RL결과-sim2real정렬-기준선v1.1-맥인수인계.md",
    HISTORY / "2026-12-02_1859_맥결과반영-기준선v1.6-잔차RL2차94-executor이해.md",
    MAC / "맥_작업기록/팀원용_PPO_잔차RL_비교_요약.md",
    MAC / "맥_작업기록/2026-12-03_0110_잔차RL2차_최종결과.md",
    MAC / "맥_작업기록/2026-12-03_0026_실물적용_제안목록.md",
)
SECRET_PATTERN = re.compile(r"mongodb\+srv://|password\s*[:=]|api[_-]?key\s*[:=]", re.IGNORECASE)


def main() -> None:
    with tempfile.TemporaryDirectory() as tmp:
        root = Path(tmp) / PACKAGE_NAME
        root.mkdir()
        copy_documents(root)
        copy_models(root / "모델")
        export_baselines(root / "기준선")
        copy_code(root)
        copy_evidence(root / "근거기록")
        refuse_secrets(root)
        if ZIP_PATH.exists():
            ZIP_PATH.unlink()
        shutil.make_archive(str(ZIP_PATH.with_suffix("")), "zip", root.parent, PACKAGE_NAME)
    print(f"완료: {ZIP_PATH} ({ZIP_PATH.stat().st_size / 1e6:.1f} MB)")


# ---------- 문서 ----------

def copy_documents(root: Path) -> None:
    shutil.copy(SOURCE / "README.md", root)
    shutil.copy(SOURCE / "RL종합_보고서용.md", root)
    shutil.copytree(SOURCE / "그림", root / "그림", ignore=shutil.ignore_patterns("sim_frames"))
    shutil.copytree(SOURCE / "표", root / "표")
    shutil.copy(REPO / "ws/src/packing_planner/config/mongo_seed.json", root / "표" / "물건DB_mongo_seed.json")
    markdown = (SOURCE / "RL종합_보고서용.md").read_text(encoding="utf-8")
    (root / "RL종합_보고서용.html").write_text(markdown_to_html(markdown, SOURCE), encoding="utf-8")


def copy_models(target: Path) -> None:
    best = target / "잔차RL2차_best"
    best.mkdir(parents=True)
    shutil.copy(RESIDUAL2_RUN / "best/best_model.zip", best)
    for name in ("config.json", "eval_offsets.jsonl", "episodes.jsonl"):
        shutil.copy(RESIDUAL2_RUN / name, best)


def export_baselines(target: Path) -> None:
    target.mkdir()
    shutil.copy(MAC_DB, target / "rl_results_mac.sqlite")
    shutil.copy(LAPTOP_DB, target / "rl_results_laptop.sqlite")
    columns = "product_id, pose, reason, success, force_n, tilt_deg, slip_mm"
    with sqlite3.connect(MAC_DB) as conn:
        rule = list(conn.execute(f"select {columns} from episodes where run_id=? order by id", (RULE_RUN,)))
        policy = list(conn.execute(f"select {columns} from episodes where run_id=? order by id", (POLICY_RUN,)))
    with open(target / "v1.6_규칙vs잔차RL2차_300판.csv", "w", newline="", encoding="utf-8-sig") as f:
        writer = csv.writer(f)
        writer.writerow(["seed", "물건", "자세", "규칙 결과", "규칙 성공", "규칙 힘 N", "규칙 미끄러짐 mm",
                         "정책 결과", "정책 성공", "정책 힘 N", "정책 미끄러짐 mm"])
        for i, (r, p) in enumerate(zip(rule, policy)):
            writer.writerow([FIRST_SEED + i, r[0], r[1], r[2], r[3], round(r[4], 2), rounded(r[6]),
                             p[2], p[3], round(p[4], 2), rounded(p[6])])


def rounded(value) -> str:
    return "" if value is None else f"{value:.2f}"


def copy_code(root: Path) -> None:
    core = root / "핵심코드"
    core.mkdir()
    for relative in CORE_CODE:
        shutil.copy(SIM / relative, core)
    shutil.copytree(SOURCE / "만들기", core / "그림_만들기", ignore=shutil.ignore_patterns("__pycache__"))
    ignore = shutil.ignore_patterns("__pycache__", "*.pyc", ".pytest_cache", "build", "install", "log")
    shutil.copytree(SIM, root / "시뮬코드/cobot2_sim", ignore=ignore)
    shutil.copytree(REPO / "ws/src/robot_control", root / "시뮬코드/robot_control", ignore=ignore)


def copy_evidence(target: Path) -> None:
    target.mkdir()
    for path in EVIDENCE:
        shutil.copy(path, target)


def refuse_secrets(root: Path) -> None:
    for path in root.rglob("*"):
        if path.suffix in {".py", ".md", ".json", ".yaml", ".yml", ".txt", ".csv"} and \
                SECRET_PATTERN.search(path.read_text(encoding="utf-8", errors="ignore")):
            raise RuntimeError(f"비밀 정보로 보이는 내용: {path.relative_to(root)}")


# ---------- md → html (이 문서에 쓴 문법만) ----------

def markdown_to_html(markdown: str, base: Path) -> str:
    body, lines, i = [], markdown.splitlines(), 0
    while i < len(lines):
        line = lines[i]
        if line.startswith("```"):
            end = lines.index("```", i + 1)
            body.append(f"<pre>{html.escape(chr(10).join(lines[i + 1:end]))}</pre>")
            i = end + 1
        elif line.startswith("|"):
            end = next((j for j in range(i, len(lines)) if not lines[j].startswith("|")), len(lines))
            body.append(table_html(lines[i:end]))
            i = end
        elif re.match(r"^(- |\d+\. )", line):
            end = next((j for j in range(i, len(lines)) if not re.match(r"^(- |\d+\. )", lines[j])), len(lines))
            tag = "ol" if line[0].isdigit() else "ul"
            items = "".join(f"<li>{inline(re.sub(r'^(- |\d+\. )', '', item))}</li>" for item in lines[i:end])
            body.append(f"<{tag}>{items}</{tag}>")
            i = end
        else:
            body.append(block_html(line, base))
            i += 1
    title = markdown.splitlines()[0].lstrip("# ")
    return PAGE.format(title=html.escape(title), body="\n".join(b for b in body if b))


def block_html(line: str, base: Path) -> str:
    image = re.match(r"!\[(.*?)\]\((.*?)\)", line)
    if image:
        data = base64.b64encode((base / image.group(2)).read_bytes()).decode()
        return f'<figure><img alt="{html.escape(image.group(1))}" src="data:image/png;base64,{data}"></figure>'
    heading = re.match(r"^(#{1,3}) (.*)", line)
    if heading:
        level = len(heading.group(1))
        return f"<h{level}>{inline(heading.group(2))}</h{level}>"
    if line.strip() == "---":
        return "<hr>"
    if line.startswith("> "):
        return f"<blockquote>{inline(line[2:])}</blockquote>"
    if re.match(r"^\*[^*].*\*$", line.strip()):
        return f'<p class="caption">{inline(line.strip()[1:-1])}</p>'
    return f"<p>{inline(line)}</p>" if line.strip() else ""


def table_html(rows: list[str]) -> str:
    cells = [[c.strip() for c in row.strip("|").split("|")] for row in rows if not re.match(r"^\|[-| :]+\|$", row)]
    head = "".join(f"<th>{inline(c)}</th>" for c in cells[0])
    body = "".join("<tr>" + "".join(f"<td>{inline(c)}</td>" for c in row) + "</tr>" for row in cells[1:])
    return f'<div class="table-wrap"><table><thead><tr>{head}</tr></thead><tbody>{body}</tbody></table></div>'


def inline(text: str) -> str:
    text = html.escape(text)
    text = re.sub(r"\*\*(.+?)\*\*", r"<strong>\1</strong>", text)
    text = re.sub(r"`(.+?)`", r"<code>\1</code>", text)
    return text


PAGE = """<!doctype html>
<html lang="ko"><head><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>{title}</title>
<style>
:root {{ --bg:#ffffff; --text:#191919; --muted:#666666; --line:#e5e5e5; --accent:#257de0; --soft:#f5f7fa; }}
@media (prefers-color-scheme: dark) {{ :root {{ --bg:#191919; --text:#efefef; --muted:#9c9c9c; --line:#333333; --accent:#338ced; --soft:#222428; }} }}
body {{ margin:0; background:var(--bg); color:var(--text); font:16px/1.65 "Noto Sans KR","Apple SD Gothic Neo","Malgun Gothic",sans-serif; }}
main {{ max-width:960px; margin:0 auto; padding:32px 16px 64px; }}
h1 {{ font-size:1.7rem; margin:0 0 12px; }} h2 {{ font-size:1.3rem; margin:40px 0 12px; }} h3 {{ font-size:1.1rem; margin:28px 0 8px; }}
hr {{ border:0; border-top:1px solid var(--line); margin:32px 0; }}
.table-wrap {{ overflow-x:auto; margin:12px 0; }}
table {{ border-collapse:collapse; width:100%; font-size:0.92rem; }}
th, td {{ border-bottom:1px solid var(--line); padding:6px 10px; text-align:left; vertical-align:top; }}
th {{ background:var(--soft); }}
figure {{ margin:16px 0 4px; }} img {{ max-width:100%; height:auto; background:#fff; border-radius:6px; }}
.caption {{ color:var(--muted); font-size:0.9rem; margin-top:4px; }}
blockquote {{ border-left:4px solid var(--accent); margin:12px 0; padding:8px 16px; background:var(--soft); }}
pre {{ background:var(--soft); padding:12px; overflow-x:auto; font-size:0.85rem; }}
code {{ background:var(--soft); padding:1px 4px; border-radius:4px; font-size:0.9em; }}
</style></head>
<body><main>
{body}
</main></body></html>
"""


if __name__ == "__main__":
    main()
