"""제어코드_안내.md → 제어코드_안내.html (파일 하나, 인터넷 없이 열림).

실행: ~/cobot2_sim_venv/bin/python make_html.py   (markdown 패키지가 있는 파이썬)
"""
from __future__ import annotations

from pathlib import Path

import markdown

FOLDER = Path(__file__).resolve().parents[1]
SOURCE = FOLDER / '제어코드_안내.md'
TARGET = FOLDER / '제어코드_안내.html'

STYLE = """
:root { color-scheme: light dark; --fg:#1d1d1f; --bg:#fff; --muted:#6e6e73; --line:#d2d2d7;
        --code-bg:#f5f5f7; --accent:#0a66c2; }
@media (prefers-color-scheme: dark) {
  :root { --fg:#e8e8ed; --bg:#161617; --muted:#a1a1a6; --line:#3a3a3c; --code-bg:#232325; --accent:#5ea8ff; }
}
body { font-family: "Noto Sans KR", "Apple SD Gothic Neo", sans-serif; color: var(--fg); background: var(--bg);
       max-width: 960px; margin: 0 auto; padding: 32px 20px 80px; line-height: 1.7; }
h1 { font-size: 1.9rem; border-bottom: 2px solid var(--fg); padding-bottom: 8px; }
h2 { font-size: 1.4rem; margin-top: 48px; border-bottom: 1px solid var(--line); padding-bottom: 6px; }
h3 { font-size: 1.12rem; margin-top: 32px; color: var(--accent); }
table { border-collapse: collapse; width: 100%; margin: 12px 0; font-size: .93rem; }
th, td { border: 1px solid var(--line); padding: 6px 10px; vertical-align: top; text-align: left; }
th { background: var(--code-bg); }
code { font-family: "D2Coding", "JetBrains Mono", monospace; font-size: .9em; background: var(--code-bg);
       padding: 1px 5px; border-radius: 4px; }
pre { background: var(--code-bg); border: 1px solid var(--line); border-radius: 8px; padding: 14px;
      overflow-x: auto; line-height: 1.5; }
pre code { background: none; padding: 0; }
blockquote { margin: 12px 0; padding: 8px 14px; border-left: 4px solid var(--accent); color: var(--muted);
             background: var(--code-bg); border-radius: 0 6px 6px 0; }
hr { border: none; border-top: 1px solid var(--line); margin: 32px 0; }
nav.toc { border: 1px solid var(--line); border-radius: 8px; padding: 10px 18px; margin: 20px 0; font-size: .95rem; }
nav.toc ul { margin: 4px 0; padding-left: 18px; }
a { color: var(--accent); }
"""


def main() -> None:
    converter = markdown.Markdown(extensions=['tables', 'fenced_code', 'toc'],
                                  extension_configs={'toc': {'toc_depth': '2-3'}})
    body = converter.convert(SOURCE.read_text(encoding='utf-8'))
    title = SOURCE.read_text(encoding='utf-8').splitlines()[0].lstrip('# ').strip()
    page = (f'<!doctype html>\n<html lang="ko">\n<head>\n<meta charset="utf-8">\n'
            f'<meta name="viewport" content="width=device-width, initial-scale=1">\n'
            f'<title>{title}</title>\n<style>{STYLE}</style>\n</head>\n<body>\n'
            f'<nav class="toc"><strong>목차</strong>{converter.toc}</nav>\n{body}\n</body>\n</html>\n')
    TARGET.write_text(page, encoding='utf-8')
    print(TARGET)


if __name__ == '__main__':
    main()
