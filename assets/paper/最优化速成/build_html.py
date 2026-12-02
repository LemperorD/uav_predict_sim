# -*- coding: utf-8 -*-
"""将 最优化基础速成教程.md 构建为离线 HTML（本地 KaTeX 渲染）。"""
import re
import markdown

SRC = "最优化基础速成教程.md"
OUT = "最优化基础速成教程.html"

md_text = open(SRC, encoding="utf-8").read()

# ---------- 1. 保护数学片段（防止 markdown 处理其中的反斜杠/下划线等） ----------
math_pool = []

def protect(m):
    math_pool.append(m.group(0))
    return f"\x00MATH{len(math_pool)-1}\x00"

# 先匹配 $$...$$（显示公式），再匹配 $...$（行内，不能跨行）
md_text = re.sub(r"\$\$(.+?)\$\$", protect, md_text, flags=re.S)
md_text = re.sub(r"\$(.+?)\$", protect, md_text)

# ---------- 2. Markdown 转换 ----------
html_body = markdown.markdown(
    md_text,
    extensions=["tables", "fenced_code", "toc", "sane_lists"],
    extension_configs={"toc": {"permalink": False}},
)

# ---------- 3. 恢复数学 ----------
def restore(m):
    idx = int(m.group(1))
    return math_pool[idx]

html_body = re.sub(r"\x00MATH(\d+)\x00", restore, html_body)

# ---------- 4. 盒子样式化：blockquote + 标签 -> 分类 div ----------
label_map = [
    (r"定义", "defn"),
    (r"定理|命题|引理|推论", "thm"),
    (r"例\s*[\d.]", "example"),
    (r"证明", "proof"),
    (r"练习", "exercise"),
    (r"注意|重要|警告|技巧", "note"),
]
lines = html_body.split("\n")
out_lines = []
i = 0
stack = []
label_re = re.compile(r"<strong>(定义|定理|命题|引理|推论|规则|第[一二三四五六七八九十]+步|例\s*[\d.]*|证明|练习|注意|重要|警告|技巧|这份教程怎么用|最后一句)")
while i < len(lines):
    line = lines[i]
    if line.strip() == "<blockquote>":
        # 找下一行里的标签
        m = label_re.search(line)
        if not m and i + 1 < len(lines):
            m = label_re.search(lines[i + 1])
        cls = "plain"
        if m:
            lab = m.group(1)
            if re.match(r"定义", lab): cls = "defn"
            elif re.match(r"定理|命题|引理|推论|规则|第[一二三四五六七八九十]+步", lab): cls = "thm"
            elif re.match(r"例", lab): cls = "example"
            elif re.match(r"证明", lab): cls = "proof"
            elif re.match(r"练习", lab): cls = "exercise"
            elif re.match(r"注意|重要|警告|技巧|这份教程怎么用|最后一句", lab): cls = "note"
        out_lines.append(f'<div class="box box-{cls}">')
        stack.append(cls)
    elif line.strip() == "</blockquote>":
        if stack:
            stack.pop()
            out_lines.append("</div>")
        else:
            out_lines.append(line)
    else:
        out_lines.append(line)
    i += 1
html_body = "\n".join(out_lines)

# ---------- 5. 显示公式：<p>$$...$$</p> -> <div class="math-display"> ----------
html_body = re.sub(
    r"<p>(\$\$.+?\$\$)</p>",
    r'<div class="math-display">\1</div>',
    html_body,
    flags=re.S,
)

CSS = """
:root{
  --bg:#f4f1ea; --card:#fffdf8; --ink:#26221a; --muted:#6b6355;
  --blue:#1d4ed8; --blue-bg:#eaf1ff; --green:#166534; --green-bg:#e9f7ee;
  --amber:#92400e; --amber-bg:#fdf3e0; --purple:#6d28d9; --purple-bg:#f3ecfd;
  --gray:#374151; --gray-bg:#f3f4f6; --red:#b91c1c; --red-bg:#fdeaea;
}
*{box-sizing:border-box}
body{margin:0;background:var(--bg);color:var(--ink);
  font-family:Georgia,"Songti SC","Noto Serif CJK SC",SimSun,serif;
  line-height:1.75;font-size:16.5px}
main{max-width:920px;margin:0 auto;padding:28px 20px 80px}
h1,h2,h3,h4{font-family:-apple-system,"PingFang SC","Microsoft YaHei",system-ui,sans-serif;
  line-height:1.35;color:#1a160f}
h1{font-size:2.0em;margin:0.2em 0 0.3em;border-bottom:3px solid #1a160f;padding-bottom:0.25em}
h2{font-size:1.5em;margin:1.8em 0 0.7em;padding:0.35em 0.5em;background:#e9e2d2;
  border-left:8px solid #1a160f;border-radius:0 8px 8px 0}
h3{font-size:1.2em;margin:1.4em 0 0.5em;border-bottom:1px dashed #b7ac96;padding-bottom:0.15em}
a{color:var(--blue);text-decoration:none}
a:hover{text-decoration:underline}
p{margin:0.7em 0}
ul,ol{margin:0.6em 0;padding-left:1.6em}
li{margin:0.3em 0}
code{font-family:ui-monospace,Menlo,Consolas,monospace;font-size:0.9em;
  background:#efe9db;padding:1px 5px;border-radius:4px}
pre{background:#2a2620;color:#f0e9d8;padding:12px 14px;border-radius:8px;overflow-x:auto}
pre code{background:none;padding:0;color:inherit}
table{border-collapse:collapse;width:100%;margin:1em 0;font-size:0.95em;background:var(--card)}
th,td{border:1px solid #d5cdbb;padding:6px 10px;text-align:left}
th{background:#e9e2d2}
/* 盒子 */
.box{border-radius:8px;padding:10px 16px;margin:16px 0;background:var(--card);
  border:1px solid #e3dcc9;border-left:6px solid #a89f8b}
.box p:first-child{margin-top:0}
.box p:last-child{margin-bottom:0}
.box-defn{border-left-color:var(--blue);background:var(--blue-bg)}
.box-thm{border-left-color:var(--green);background:var(--green-bg)}
.box-example{border-left-color:var(--gray);background:var(--gray-bg)}
.box-proof{border-left-color:#94a3b8;background:#f6f8fb;border-left-style:dotted}
.box-exercise{border-left-color:var(--purple);background:var(--purple-bg)}
.box-note{border-left-color:var(--amber);background:var(--amber-bg)}
/* 折叠块 */
details{background:var(--card);border:1px solid #e3dcc9;border-radius:8px;
  margin:12px 0;padding:6px 14px}
details[open]{padding-bottom:12px}
summary{cursor:pointer;font-weight:600;color:#5b4a2f;padding:6px 0;
  font-family:-apple-system,"PingFang SC","Microsoft YaHei",system-ui,sans-serif}
summary:hover{color:#000}
details p{margin:0.6em 0}
/* 显示公式 */
.math-display{margin:1em 0;text-align:center;overflow-x:auto;padding:4px 0}
/* 目录 */
.toc{background:var(--card);border:1px solid #e3dcc9;border-radius:8px;
  padding:14px 22px;margin:18px 0;font-size:0.95em}
.toc ul{list-style:none;padding-left:0.6em}
.toc ul ul{padding-left:1.4em}
.toc li{margin:0.25em 0}
@media print{
  body{background:#fff}
  .box,details,.toc{background:#fff}
  summary{color:#000}
}
"""

HTML_TEMPLATE = """<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>最优化基础速成教程（HW3 攻略）</title>
<link rel="stylesheet" href="kfx/katex.min.css">
<style>{css}</style>
<script defer src="kfx/katex.min.js"></script>
<script defer src="kfx/auto-render.min.js"></script>
<script>
document.addEventListener("DOMContentLoaded", function () {{
  renderMathInElement(document.body, {{
    delimiters: [
      {{left: "$$", right: "$$", display: true}},
      {{left: "$", right: "$", display: false}}
    ],
    throwOnError: false
  }});
}});
</script>
</head>
<body>
<main>
{body}
</main>
</body>
</html>
"""

final = HTML_TEMPLATE.format(css=CSS, body=html_body)
open(OUT, "w", encoding="utf-8").write(final)
print("written:", OUT, len(final), "bytes")

# 快速自检
issues = []
if "\x00MATH" in final:
    issues.append("leftover math placeholders")
if "<!--MORE-->" in final:
    issues.append("leftover MORE marker")
n_open = final.count("<blockquote>"); n_close = final.count("</blockquote>")
if n_open or n_close:
    issues.append(f"unconverted blockquotes open={n_open} close={n_close}")
import os
for f in ["kfx/katex.min.css", "kfx/katex.min.js", "kfx/auto-render.min.js", "kfx/fonts/KaTeX_Main-Regular.woff2"]:
    if not os.path.exists(f):
        issues.append(f"missing asset {f}")
print("issues:", issues if issues else "none")
