#!/usr/bin/env python3
"""Build self-contained HTML and print-quality PDF report using markdown-it-py,
embedded vector SVGs, and headless Chromium.
"""

from __future__ import annotations

import csv
import html
import json
import re
import subprocess
from pathlib import Path

from markdown_it import MarkdownIt

ROOT_DIR = Path(__file__).resolve().parent.parent
DATA_DIR = ROOT_DIR / "data"
NOTES_DIR = ROOT_DIR / "notes"
SAMPLES_DIR = DATA_DIR / "samples"
TOOLS_DIR = ROOT_DIR / "tools"
OUT_PDF = ROOT_DIR / "雾境驰援_仿真调研报告.pdf"
OUT_HTML = TOOLS_DIR / "_report_print.html"


def render_markdown(md_text: str) -> str:
    md = MarkdownIt("commonmark", {"html": False, "linkify": False}).enable("table")
    # Convert relative links inside notes to readable text + anchor/URL preservation
    return md.render(md_text)


def load_svg_inline(name: str) -> str:
    svg_text = (SAMPLES_DIR / name).read_text(encoding="utf-8")
    # Ensure SVG scales cleanly inside A4 print width
    svg_text = re.sub(
        r"<svg\s+",
        '<svg style="width:100%;height:auto;max-height:195mm;display:block;margin:0 auto;" ',
        svg_text,
        count=1,
    )
    return svg_text


def build_appendix_sources() -> str:
    with (DATA_DIR / "sources.tsv").open("r", encoding="utf-8", newline="") as f:
        rows = list(csv.DictReader(f, delimiter="\t"))

    cat_counts: dict[str, int] = {}
    for r in rows:
        cat_counts[r["分类"]] = cat_counts.get(r["分类"], 0) + 1

    badges = " · ".join(f"{html.escape(k)}：{v} 条" for k, v in cat_counts.items())
    priority_rows = [
        r
        for r in rows
        if r["编号"].startswith(("A", "V01", "V04", "M03", "M05", "M06", "M07", "S01", "S02", "R01", "R03", "R04", "T01", "T10", "T31"))
    ]

    trs = []
    for r in priority_rows:
        trs.append(
            f"<tr>"
            f"<td><code>{html.escape(r['编号'])}</code></td>"
            f"<td>{html.escape(r['分类'])}</td>"
            f"<td>{html.escape(r['资料或作者'])}</td>"
            f"<td>{html.escape(r['版本或时间'])}</td>"
            f"<td>{html.escape(r['开发价值与边界'])}</td>"
            f"</tr>"
        )

    return f"""
<section class="chapter">
  <h1>附录　资料索引摘要（全量 117 条）</h1>
  <p class="lead">完整 117 条原始链接维护于 <code>data/sources.tsv</code>。分类统计：{badges}。</p>
  <p>下表节选核心规则、演示、历史手册、队伍自述与关键工程文档条目供查阅：</p>
  <table>
    <thead>
      <tr><th style="width:52px">编号</th><th style="width:68px">分类</th><th style="width:160px">资料或作者</th><th style="width:92px">版本或时间</th><th>开发价值与边界</th></tr>
    </thead>
    <tbody>
      {''.join(trs)}
    </tbody>
  </table>
</section>
"""


def build_html() -> str:
    constraints = json.loads((DATA_DIR / "constraints.json").read_text(encoding="utf-8"))
    base = json.loads((SAMPLES_DIR / "demo_fog_baseline.json").read_text(encoding="utf-8"))
    fused = json.loads((SAMPLES_DIR / "demo_fog_fused.json").read_text(encoding="utf-8"))

    notes = [
        ("第一部分 · 赛题证据与变量边界", NOTES_DIR / "01_雾境驰援证据与变量.md"),
        ("第二部分 · 第 21 届模型组实装演变", NOTES_DIR / "02_21届模型组的实装演变.md"),
        ("第三部分 · 仿真技术选型与架构设计", NOTES_DIR / "03_仿真技术选型与架构设计.md"),
        ("第四部分 · 仿真样例验证与推进路线", NOTES_DIR / "04_仿真样例验证与推进路线.md"),
    ]
    note_sections = []
    for label, path in notes:
        body = render_markdown(path.read_text(encoding="utf-8"))
        note_sections.append(
            f'<section class="chapter"><div class="section-kicker">{html.escape(label)}</div>{body}</section>'
        )

    bm = base["metrics"]
    fm = fused["metrics"]

    figures_html = f"""
<section class="chapter">
  <div class="section-kicker">第五部分 · 仿真场景与实验矢量图表</div>
  <h1>关键几何与闭环实验可视化</h1>
  <figure class="fig-box">
    {load_svg_inline("fig_21_oval.svg")}
    <figcaption>图 1　第 21 届人工智能模型组 5×4 m 示例环道几何重构（理论闭合长度 11.368 m，6 隐藏门 + 拱门）。</figcaption>
  </figure>
  <figure class="fig-box">
    {load_svg_inline("fig_22_fog_demo.svg")}
    <figcaption>图 2　第 22 届 3.20×2.40 m 实验场俯视图：纯视觉基线碰撞（{bm['cylinder_collision_count']} 次）vs 融合避障（{fm['cylinder_collision_count']} 次碰撞、{fm['boundary_touch_count']} 次出界）。</figcaption>
  </figure>
  <figure class="fig-box">
    {load_svg_inline("fig_22_dual_views.svg")}
    <figcaption>图 3　入雾前 / 近全白雾避障 / 出雾恢复三阶段对照：裁判全局视口 vs 车端双 720×540 逻辑口（显示滞后 {fused['display_delay_ms']} ms）。</figcaption>
  </figure>
  <figure class="fig-box">
    {load_svg_inline("fig_22_telemetry.svg")}
    <figcaption>图 4　车速、白雾遮蔽度与车体距实体圆柱物理净距时序对照（最小净距 {fm['min_cylinder_clearance_m']:.4f} m vs {bm['min_cylinder_clearance_m']:.4f} m）。</figcaption>
  </figure>
</section>
"""

    open_q_rows = "".join(
        f"<tr><td><code>{html.escape(q['id'])}</code></td><td>{html.escape(q['priority'])}</td>"
        f"<td>{html.escape(q['topic'])}</td><td>{html.escape(q['conservative_design'])}</td>"
        f"<td>{html.escape(q['release_condition'])}</td></tr>"
        for q in constraints["open_questions"]
    )

    return f"""<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8" />
<title>第 22 届智能车「雾境驰援」仿真调研与原型报告</title>
<style>
  @page {{
    size: A4;
    margin: 16mm 14mm 18mm 14mm;
  }}
  * {{ box-sizing: border-box; }}
  body {{
    font-family: "Source Han Sans CN", "Noto Sans CJK SC", "Microsoft YaHei", sans-serif;
    font-size: 9.5pt;
    line-height: 1.55;
    color: #0f172a;
    margin: 0;
  }}
  .cover {{
    min-height: 245mm;
    display: flex;
    flex-direction: column;
    justify-content: space-between;
    padding: 18mm 6mm 10mm 6mm;
    border-top: 6px solid #1e40af;
    page-break-after: always;
  }}
  .cover-tag {{
    display: inline-block;
    background: #eff6ff;
    color: #1d4ed8;
    border: 1px solid #bfdbfe;
    padding: 4px 12px;
    border-radius: 999px;
    font-size: 9pt;
    font-weight: 700;
  }}
  .cover h1 {{
    font-size: 24pt;
    line-height: 1.25;
    margin: 14px 0 10px 0;
    color: #0f172a;
  }}
  .cover-sub {{
    font-size: 11.5pt;
    color: #334155;
    margin-bottom: 18px;
  }}
  .summary-grid {{
    display: grid;
    grid-template-columns: repeat(3, 1fr);
    gap: 10px;
    margin: 16px 0;
  }}
  .kpi {{
    background: #f8fafc;
    border: 1px solid #cbd5e1;
    border-radius: 6px;
    padding: 10px;
  }}
  .kpi .k {{ font-size: 8.2pt; color: #64748b; }}
  .kpi .v {{ font-size: 12pt; font-weight: 700; color: #0f172a; margin-top: 3px; }}
  .chapter {{
    page-break-before: always;
  }}
  .section-kicker {{
    font-size: 8.5pt;
    font-weight: 700;
    color: #1d4ed8;
    text-transform: uppercase;
    letter-spacing: 0.5px;
    margin-bottom: 4px;
  }}
  h1 {{ font-size: 15.5pt; color: #0f172a; border-bottom: 2px solid #1e40af; padding-bottom: 4px; margin-top: 0; }}
  h2 {{ font-size: 12pt; color: #1e3a8a; margin-top: 14px; margin-bottom: 6px; break-after: avoid; }}
  p {{ margin: 5px 0 8px 0; text-align: justify; }}
  ul, ol {{ margin: 4px 0 8px 0; padding-left: 18px; }}
  li {{ margin-bottom: 3px; }}
  blockquote {{
    margin: 8px 0;
    padding: 8px 12px;
    background: #f8fafc;
    border-left: 3.5px solid #2563eb;
    color: #334155;
  }}
  code {{
    font-family: "Maple Mono CN", "DejaVu Sans Mono", monospace;
    font-size: 8.3pt;
    background: #f1f5f9;
    padding: 1px 4px;
    border-radius: 3px;
  }}
  pre {{
    background: #0f172a;
    color: #e2e8f0;
    padding: 8px 10px;
    border-radius: 5px;
    overflow-x: auto;
    white-space: pre-wrap;
    word-break: break-word;
    break-inside: avoid;
  }}
  pre code {{ background: transparent; color: inherit; padding: 0; }}
  table {{
    width: 100%;
    border-collapse: collapse;
    margin: 8px 0 12px 0;
    font-size: 8.3pt;
    table-layout: fixed;
  }}
  th, td {{
    border: 1px solid #cbd5e1;
    padding: 5px 6px;
    vertical-align: top;
    word-wrap: break-word;
    overflow-wrap: break-word;
  }}
  th {{ background: #eff6ff; color: #1e3a8a; font-weight: 700; text-align: left; }}
  tr {{ break-inside: avoid; }}
  .fig-box {{
    margin: 10px 0 14px 0;
    padding: 8px;
    border: 1px solid #cbd5e1;
    border-radius: 6px;
    background: #ffffff;
    break-inside: avoid;
  }}
  figcaption {{
    margin-top: 6px;
    font-size: 8.5pt;
    color: #475569;
    text-align: center;
  }}
  a {{ color: #1d4ed8; text-decoration: none; }}
</style>
</head>
<body>
<section class="cover">
  <div>
    <span class="cover-tag">全国大学生智能汽车竞赛第 22 届（2027 赛季）· 调研与仿真基线</span>
    <h1>「雾境驰援」仿真调研与原型工程报告</h1>
    <p class="cover-sub">围绕“真实蓝地阿克曼运动 + 手机双 720×540 增强现实画面 + 车载测距避障”的规则核查、第 21 届历史演变对照、技术选型与闭环仿真验证。</p>

    <div class="summary-grid">
      <div class="kpi"><div class="k">规则快照日期</div><div class="v">2026-12-18</div></div>
      <div class="kpi"><div class="k">物理蓝地内沿</div><div class="v">3.20 × 2.40 m</div></div>
      <div class="kpi"><div class="k">车辆覆盖上限</div><div class="v">≤ 0.30 m / 高 ≤ 0.15 m</div></div>
      <div class="kpi"><div class="k">融合策略闭环表现</div><div class="v">0 碰撞 · 0 出界</div></div>
      <div class="kpi"><div class="k">纯视觉基线对照</div><div class="v">白雾中撞击 cyl_fog_1</div></div>
      <div class="kpi"><div class="k">第 22 届正式计分</div><div class="v">null（严禁捏造）</div></div>
    </div>

    <h2>核心未决项总览（按 P0/P1 保守设计边界）</h2>
    <table>
      <thead>
        <tr><th style="width:58px">编号</th><th style="width:44px">级别</th><th style="width:150px">未决事项</th><th>当前保守工程方案</th><th style="width:140px">解除条件</th></tr>
      </thead>
      <tbody>{open_q_rows}</tbody>
    </table>
  </div>
  <div style="font-size:8.5pt; color:#64748b; border-top:1px solid #cbd5e1; padding-top:8px;">
    查证口径严格区分：细则已写 (rule_written) · 答疑方向 (qa_direction) · 演示观察 (demo_observation) · 队伍自述 (team_reported) · 工程假设 (engineering_assumption)。<br/>
    全量源码、数据快照与交互式双视角 HTML 回放器位于工作目录 <code>~/项目/智能车_雾境驰援/docs/research/</code>。
  </div>
</section>

{''.join(note_sections)}
{figures_html}
{build_appendix_sources()}
</body>
</html>
"""


def main() -> None:
    html_content = build_html()
    OUT_HTML.write_text(html_content, encoding="utf-8")

    cmd = [
        "chromium",
        "--headless",
        "--no-sandbox",
        "--disable-gpu",
        "--no-pdf-header-footer",
        f"--print-to-pdf={OUT_PDF}",
        OUT_HTML.resolve().as_uri(),
    ]
    proc = subprocess.run(cmd, capture_output=True, text=True, check=False)
    if proc.returncode != 0 or not OUT_PDF.exists():
        raise RuntimeError(f"Chromium print-to-pdf failed ({proc.returncode}): {proc.stderr}")

    # Clean intermediate print HTML so tools/ stays tidy
    OUT_HTML.unlink(missing_ok=True)
    print(f"[OK] Generated PDF: {OUT_PDF} ({OUT_PDF.stat().st_size} bytes)")


if __name__ == "__main__":
    main()
