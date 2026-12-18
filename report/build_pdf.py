"""Render report/racing_report.md to report/COMP7608A_Racing_Report.pdf.

pandoc (Markdown -> standalone HTML) then Node Playwright Chromium (HTML -> A4 PDF).
"""
import json
import os
import subprocess
from pathlib import Path

HERE = Path(__file__).resolve().parent
CSS = """
@page { size: A4; margin: 18mm 17mm 18mm 17mm; }
html { font-family: 'Noto Serif', 'DejaVu Serif', Georgia, serif; font-size: 10pt; color: #1f2a2e; line-height: 1.38; }
body { margin: 0; }
h1 { font-family: 'Noto Sans', 'DejaVu Sans', sans-serif; font-size: 19pt; margin: 0 0 2pt; color: #16302e; }
h2 { font-family: 'Noto Sans', 'DejaVu Sans', sans-serif; font-size: 13pt; margin: 16pt 0 5pt; color: #16302e;
     border-bottom: 1px solid #c9d2d0; padding-bottom: 2pt; break-after: avoid; }
h3 { font-family: 'Noto Sans', 'DejaVu Sans', sans-serif; font-size: 10.8pt; margin: 11pt 0 3pt; color: #2f6f6a; break-after: avoid; }
p { margin: 0 0 6pt; text-align: justify; hyphens: auto; }
ul, ol { margin: 0 0 6pt; padding-left: 16pt; }
li { margin-bottom: 2pt; }
table { border-collapse: collapse; width: 100%; margin: 4pt 0 9pt; font-size: 8.4pt; line-height: 1.3; break-inside: avoid; }
th { background: #24423f; color: #fff; text-align: left; font-family: 'Noto Sans', 'DejaVu Sans', sans-serif; font-weight: 600; padding: 3pt 5pt; }
td { border-bottom: 1px solid #d9dfde; padding: 2.6pt 5pt; vertical-align: top; }
tr:nth-child(even) td { background: #f4f7f6; }
code { font-family: 'DejaVu Sans Mono', monospace; font-size: 8.2pt; background: #eef2f1; padding: 0 2pt; border-radius: 2px; }
th code { background: transparent; color: #fff; padding: 0; }
pre { background: #eef2f1; padding: 5pt 7pt; font-size: 8pt; border-radius: 3px; break-inside: avoid; white-space: pre-wrap; }
pre code { background: none; padding: 0; }
figure { margin: 6pt 0 10pt; break-inside: avoid; text-align: center; }
figure img { max-width: 100%; }
figcaption { font-size: 8.4pt; color: #55605f; margin-top: 2pt; text-align: left; }
.subtitle { font-family: 'Noto Sans', 'DejaVu Sans', sans-serif; color: #55605f; font-size: 10pt; margin-bottom: 10pt; }
blockquote { margin: 6pt 0; padding: 4pt 9pt; border-left: 3px solid #2f6f6a; background: #f1f6f5; }
blockquote p { margin: 0; }
"""


def main():
    css = HERE / 'report.css'
    css.write_text(CSS)
    html = HERE / 'racing_report.html'
    subprocess.run(['pandoc', str(HERE / 'racing_report.md'), '-s', '-o', str(html), '--css', 'report.css',
                    '--metadata', 'pagetitle=COMP7608A Formula Racing Report', '--resource-path', str(HERE)],
                   check=True)
    pdf = HERE / 'COMP7608A_Racing_Report.pdf'
    footer = ('<div style="font-size:7.5pt;color:#7a8584;width:100%;text-align:center;">'
              '<span class="pageNumber"></span> / <span class="totalPages"></span></div>')
    js = f"""
const {{ chromium }} = require('playwright');
(async () => {{
  const b = await chromium.launch();
  const p = await b.newPage();
  await p.goto({json.dumps(html.as_uri())}, {{ waitUntil: 'networkidle' }});
  await p.pdf({{ path: {json.dumps(str(pdf))}, format: 'A4', printBackground: true,
    displayHeaderFooter: true, headerTemplate: '<span></span>', footerTemplate: {json.dumps(footer)},
    margin: {{ top: '17mm', bottom: '17mm', left: '16mm', right: '16mm' }} }});
  await b.close();
}})();
"""
    npm_root = subprocess.run(['npm', 'root', '-g'], capture_output=True, text=True, check=True).stdout.strip()
    subprocess.run(['node', '-e', js], check=True, env={**os.environ, 'NODE_PATH': npm_root})
    print('wrote', pdf)


if __name__ == '__main__':
    main()
