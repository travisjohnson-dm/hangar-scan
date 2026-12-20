"""Makes BOM.pdf and write-up.pdf from the Markdown files. Needs Google Chrome.

    uv run --with markdown python docs/build.py [path/to/chrome]
"""

import re
import subprocess
import sys
import tempfile
from pathlib import Path

import markdown

DOCS = Path(__file__).resolve().parent
CHROME = sys.argv[1] if len(sys.argv) > 1 else "/Applications/Google Chrome.app/Contents/MacOS/Google Chrome"
STYLE = """
@page { size: A4; margin: 16mm 15mm; }
body { font: 10pt/1.45 Helvetica, Arial, sans-serif; color: #1b2430; }
h1 { font-size: 21pt; margin: 0 0 8pt; } h2 { font-size: 14pt; margin: 18pt 0 6pt; } h1, h2 { break-after: avoid; }
p, ul, ol { margin: 0 0 7pt; } li { margin-bottom: 2.5pt; } a { color: #0b5cad; text-decoration: none; }
table { border-collapse: collapse; width: 100%; margin: 6pt 0 10pt; font-size: 8.8pt; }
th, td { border-bottom: .6pt solid #cdd4dc; padding: 4pt 6pt; text-align: left; vertical-align: top; }
th { border-bottom: 1.2pt solid #1b2430; } table, tr { break-inside: avoid; }
[style*="right"] { text-align: right; white-space: nowrap; }
img { max-width: 100%; max-height: 105mm; display: block; margin: 6pt auto 3pt; } p:has(img) { break-inside: avoid; }
em { color: #4a5563; } code { font-size: 9pt; } pre { background: #f3f5f7; padding: 7pt; border-radius: 4pt; }
"""

for source, target in (("bom.md", "BOM.pdf"), ("write-up.md", "write-up.pdf")):
    text = (DOCS / source).read_text()
    page = DOCS / f".{source}.html"
    title = text.splitlines()[0].lstrip("# ")
    body = markdown.markdown(text, extensions=["tables", "fenced_code", "sane_lists"])
    body = re.sub(r'<a href="(?!https?:)[^"]*">(.*?)</a>', r"\1", body)  # links to files next to it would break
    page.write_text(f"<!doctype html><html lang=en><meta charset=utf-8><title>{title}</title><style>{STYLE}</style>{body}")
    try:
        with tempfile.TemporaryDirectory() as profile:
            subprocess.run([CHROME, "--headless=new", f"--user-data-dir={profile}", "--no-pdf-header-footer",
                            f"--print-to-pdf={DOCS / target}", page.as_uri()], check=True, capture_output=True, timeout=120)
    finally:
        page.unlink()
    print(DOCS / target)
