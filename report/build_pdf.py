"""Render report/racing_report.md to report/COMP7608A_Racing_Report.pdf.

pandoc (Markdown -> standalone HTML) then Node Playwright Chromium (HTML -> A4 PDF).
"""
import json
import os
import subprocess
from pathlib import Path

HERE = Path(__file__).resolve().parent
CSS = """
@page { size: A4; }
html { font-family: 'Liberation Serif', 'Times New Roman', serif; font-size: 11pt; color: #000; line-height: 1.35; }
body { margin: 0; }
h1 { font-size: 17pt; font-weight: bold; text-align: center; margin: 0 0 4pt; }
.subtitle { text-align: center; font-size: 11pt; margin-bottom: 14pt; }
h2 { font-size: 13pt; font-weight: bold; margin: 14pt 0 4pt; break-after: avoid; }
h3 { font-size: 11pt; font-weight: bold; margin: 9pt 0 2pt; break-after: avoid; }
p { margin: 0 0 6pt; text-align: justify; }
ul, ol { margin: 0 0 6pt; padding-left: 18pt; }
li { margin-bottom: 1pt; }
p.eq { text-align: center; font-style: italic; margin: 4pt 0 8pt; }
p.tcap { text-align: center; font-size: 10pt; margin: 8pt 0 2pt; break-after: avoid; }
table { border-collapse: collapse; width: 100%; margin: 2pt 0 10pt; font-size: 9.5pt; line-height: 1.25;
        border-top: 1.2pt solid #000; border-bottom: 1.2pt solid #000; break-inside: avoid; }
th { text-align: left; font-weight: bold; padding: 3pt 5pt; border-bottom: 0.6pt solid #000; }
td { padding: 2.5pt 5pt; vertical-align: top; border-bottom: 0.4pt solid #bbb; }
tr:last-child td { border-bottom: none; }
code { font-family: 'Liberation Mono', 'Courier New', monospace; font-size: 9.5pt; }
figure { margin: 6pt 0 10pt; break-inside: avoid; text-align: center; }
figure img { max-width: 100%; }
figcaption { font-size: 10pt; margin-top: 2pt; text-align: center; }
"""


def main():
    css = HERE / 'report.css'
    css.write_text(CSS)
    html = HERE / 'racing_report.html'
    subprocess.run(['pandoc', str(HERE / 'racing_report.md'), '-s', '-o', str(html), '--css', 'report.css',
                    '--metadata', 'pagetitle=COMP7608A Formula Racing Report', '--resource-path', str(HERE)],
                   check=True)
    pdf = HERE / 'COMP7608A_Racing_Report.pdf'
    footer = ('<div style="font-size:9pt;font-family:Liberation Serif,serif;color:#000;width:100%;text-align:center;">'
              '<span class="pageNumber"></span></div>')
    js = f"""
const {{ chromium }} = require('playwright');
(async () => {{
  const b = await chromium.launch();
  const p = await b.newPage();
  await p.goto({json.dumps(html.as_uri())}, {{ waitUntil: 'networkidle' }});
  await p.pdf({{ path: {json.dumps(str(pdf))}, format: 'A4', printBackground: true,
    displayHeaderFooter: true, headerTemplate: '<span></span>', footerTemplate: {json.dumps(footer)},
    margin: {{ top: '25mm', bottom: '25mm', left: '25mm', right: '25mm' }} }});
  await b.close();
}})();
"""
    npm_root = subprocess.run(['npm', 'root', '-g'], capture_output=True, text=True, check=True).stdout.strip()
    subprocess.run(['node', '-e', js], check=True, env={**os.environ, 'NODE_PATH': npm_root})
    print('wrote', pdf)


if __name__ == '__main__':
    main()
