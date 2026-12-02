#!/usr/bin/env python3
"""Build a portable Windows reading index and ZIP from the curated reading plan."""
import argparse
import html
import re
from pathlib import Path
from zipfile import ZipFile, ZIP_DEFLATED

ROOT = Path(__file__).resolve().parents[1]
PRIORITY = {'Tang2025', 'Nacar2025', 'vanBreugel2020', 'Islam2026', 'Pliska2024'}


def inline(text):
    text = html.escape(text).replace('../paper/', '')
    text = re.sub(r'\[([^]]+)\]\(([^)]+)\)', r'<a href="\2">\1</a>', text)
    text = re.sub(r'\*\*([^*]+)\*\*', r'<strong>\1</strong>', text)
    return re.sub(r'`([^`]+)`', r'<code>\1</code>', text)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--zip', type=Path, default=ROOT/'outputs/uav_reading_20261202.zip')
    args = parser.parse_args()
    plan = (ROOT/'assets/docs/reading_plan_20261202.md').read_text()
    section = plan.split('## 核心文献卡片')[1].split('## “导数状态')[0]
    rows = [[c.strip() for c in line.strip('|').split('|')] for line in section.splitlines() if line.startswith('| **')]
    assert len(rows) == 13
    bib = (ROOT/'assets/docs/related_work.bib').read_text()
    records = dict(re.findall(r'@\w+\{([^,]+),\n(.*?)\n\}', bib, re.S))
    def field(key, name):
        match = re.search(r'^\s*'+name+r'\s*=\s*\{(.*)\},?$', records[key], re.M)
        return match.group(1).replace('{', '').replace('}', '') if match else ''
    cards = []; catalog = []; pdfs = set()
    for i, (title, links, focus, questions, role) in enumerate(rows, 1):
        key = re.search(r'\*\*([A-Za-z]+\d{4}(?:RC)?)', title)[1]
        local = re.findall(r'\]\(\.\./paper/([^)]*\.pdf)\)', links)
        for filename in local:
            assert (ROOT/'assets/paper'/filename).is_file()
            pdfs.add(ROOT/'assets/paper'/filename)
        priority = '优先精读' if key in PRIORITY else '背景/方法参考'
        access = '已有本地PDF，可离线阅读' if local else '在线阅读，需要联网'
        venue = field(key, 'journal') or field(key, 'booktitle') or 'arXiv 作者预印本'
        authors = field(key, 'author').replace(' and ', '; ')
        cards.append(f'''<article id="{key}"><div class="tags"><span>{i:02d} · {priority}</span><span>{access}</span></div>
<h2>{inline(title)}</h2><p class="meta">{html.escape(authors)}<br>{html.escape(venue)} · {field(key, 'year')}</p>
<p class="links">{inline(links)}</p><dl><dt>重点章节</dt><dd>{inline(focus)}</dd><dt>阅读问题</dt><dd>{inline(questions)}</dd><dt>用于论文</dt><dd>{inline(role)}</dd></dl></article>''')
        catalog.append(f'| {i:02d} | {priority} | {title} | {venue} | {access} | {links} |')
    page = '''<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>我要看的论文题录 · UAV Related Work</title><style>
*{box-sizing:border-box}body{margin:0;background:#f1f5f9;color:#17243b;font:16px/1.75 "Segoe UI","Microsoft YaHei",sans-serif}main{max-width:1050px;margin:auto;padding:32px 22px 70px}h1{font-size:32px;margin:0 0 12px}h2{font-size:20px;line-height:1.5;margin:12px 0}a{color:#075eaa;overflow-wrap:anywhere}header,article,nav{background:white;border:1px solid #d9e2ec;border-radius:12px;padding:24px;margin-bottom:18px}.tags{display:flex;gap:10px;flex-wrap:wrap}.tags span{font-size:13px;background:#e6f1fc;padding:3px 10px;border-radius:6px}.meta{color:#536579;font-size:14px}.links a{display:inline-block;margin-right:10px}dt{font-weight:bold;margin-top:12px}dd{margin-left:0}code{background:#f1f5f9;padding:2px 4px}nav a{display:inline-block;margin:4px 14px 4px 0}@media print{body{background:white}article{break-inside:avoid}a{color:inherit}}
</style><main><header><h1>我要看的论文题录</h1><p>2026年12月2日整理 · 13篇核心文献 · 5篇优先精读</p>
<p><strong>Windows：解压整个阅读包，双击根目录 START_HERE.html。</strong>此页面和4篇已有PDF可以离线打开；其余9篇提供联网阅读入口。未下载的文章不标成离线全文。</p>
<p>先读：Tang2025（LIMM）、Nacar2025（VECTOR）、vanBreugel2020（含噪微分）、Islam2026（物理残差）、Pliska2024（非合作跟踪）。</p>
<p><a href="../docs/reading_plan_20261202.md">详细日程与阅读笔记问题</a> · <a href="../docs/related_work.md">Related Work 中文</a> · <a href="../docs/related_work_en.md">English draft</a> · <a href="../docs/related_work.bib">BibTeX（可导入文献管理器）</a></p>
<p>以下是要读的文献。Related Work中英文稿是论文正文草稿，BibTeX是引用数据库，均与本题录分开。</p></header><nav>'''
    for row in rows:
        key = row[0].split('**')[1].split(' /')[0]
        page += f'<a href="#{key}">{html.escape(row[0].split("**")[1])}</a>'
    page += '</nav>'+''.join(cards)+'</main></html>\n'
    (ROOT/'assets/paper/READING_LIST.html').write_text(page)
    (ROOT/'assets/paper/READING_LIST.md').write_text('# 我要看的论文题录\n\nWindows请打开同目录[READING_LIST.html](READING_LIST.html)，或根目录START_HERE.html。\n\n13篇核心文献，其中4篇已有本地PDF，9篇需联网阅读。优先精读5篇已标记。作者、年份与出处完整记录见[引用库](../docs/related_work.bib)。\n\n| 序号 | 优先级 | 文献完整题名 / 引用键 | 出处 | 获取方式 | 阅读入口 |\n| --- | --- | --- | --- | --- | --- |\n'+'\n'.join(catalog)+'\n\n详细章节、每日安排和阅读问题见[阅读计划](../docs/reading_plan_20261202.md)。\n')
    start = '''<!doctype html><html lang="zh-CN"><meta charset="utf-8"><title>开始阅读论文</title><body style="max-width:850px;margin:60px auto;padding:24px;font:18px/1.8 'Microsoft YaHei',sans-serif"><h1>开始阅读论文</h1><p>在Windows解压整个文件夹后，用Edge或Chrome打开本页。阅读不需要Python或ROS。</p><h2><a href="assets/paper/READING_LIST.html">打开：我要看的论文题录（13篇）</a></h2><p>题录标出了5篇优先精读文献、4篇已有本地PDF和9篇联网阅读文献。</p><p><a href="assets/docs/reading_plan_20261202.md">每日阅读安排</a> · <a href="assets/docs/related_work.md">中文正文草稿</a> · <a href="assets/docs/related_work_en.md">英文正文草稿</a> · <a href="assets/docs/related_work.bib">BibTeX引用库</a></p><p><a href="assets/reports/baseline_formal_20261202/comparison.png">baseline评测图</a> · <a href="assets/reports/20261202-baseline-formal.md">评测报告</a></p><p>Markdown文档可用VS Code阅读。本包包含已有PDF和研究文档；训练权重、原始仿真数据留在Linux的outputs目录。</p></body></html>\n'''
    (ROOT/'START_HERE.html').write_text(start)
    files = {ROOT/'START_HERE.html', ROOT/'assets/paper/README.md', ROOT/'assets/paper/READING_LIST.html', ROOT/'assets/paper/READING_LIST.md', *pdfs}
    for folder, pattern in [('assets/docs','*.md'),('assets/docs','*.tex'),('assets/docs','*.bib'),('assets/plan','*.md')]:
        files.update((ROOT/folder).glob(pattern))
    files.update(p for p in (ROOT/'assets/reports').rglob('*') if p.is_file())
    files.add(ROOT/'src/predictor/learning/BENCHMARK_README.md')
    args.zip.parent.mkdir(parents=True, exist_ok=True)
    with ZipFile(args.zip,'w',ZIP_DEFLATED) as archive:
        for file in sorted(files): archive.write(file,'uav_reading_20261202/'+file.relative_to(ROOT).as_posix())
        assert archive.testzip() is None
    print(f'13 entries, {len(pdfs)} local PDFs; {len(files)} files in {args.zip}')

if __name__ == '__main__': main()
