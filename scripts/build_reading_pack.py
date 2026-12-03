#!/usr/bin/env python3
"""Build categorized Windows reading pages/shortcuts and a portable ZIP.

The canonical bibliography is assets/paper/paper_catalog.json. No network,
PDF downloads, Python runtime or ROS is required to use the generated pages.
"""
import argparse
import html
import json
import re
from pathlib import Path
from zipfile import ZipFile, ZIP_DEFLATED

ROOT = Path(__file__).resolve().parents[1]


def inline(text):
    text = html.escape(text)
    text = re.sub(r'\[([^]]+)\]\(([^)]+)\)', r'<a href="\2">\1</a>', text)
    text = re.sub(r'\*\*([^*]+)\*\*', r'<strong>\1</strong>', text)
    return re.sub(r'`([^`]+)`', r'<code>\1</code>', text)


def local_pdf(link):
    return link.startswith('../paper/') and link.endswith('.pdf')


def render(root, catalog):
    papers = catalog['papers']; date = catalog['updated']; total = len(papers)
    keys = [p['key'] for p in papers]
    if len(keys) != len(set(keys)): raise ValueError('Duplicate paper key')
    category_ids = {c['id'] for c in catalog['categories']}
    if any(p['category'] not in category_ids for p in papers): raise ValueError('Unknown category')
    bib = (root/'assets/docs/related_work.bib').read_text()
    bibkeys = set(re.findall(r'@\w+\{([^,]+),', bib))
    if not set(keys) <= bibkeys: raise ValueError('Paper missing from BibTeX')
    pdfs = set()
    offline = 0
    for paper in papers:
        found = False
        for link in paper['links']:
            if local_pdf(link['url']):
                path = (root/'assets/docs'/link['url']).resolve()
                if not path.is_file(): raise FileNotFoundError(path)
                pdfs.add(path); found = True
            elif not link['url'].startswith('https://'):
                raise ValueError('Expected HTTPS source or a local PDF')
        offline += int(found)
    online = total-offline
    css = '''*{box-sizing:border-box}body{margin:0;background:#f1f5f9;color:#17243b;font:16px/1.75 "Segoe UI","Microsoft YaHei",sans-serif}main{max-width:1100px;margin:auto;padding:30px 22px 70px}h1{font-size:32px}h2{font-size:23px}h3{font-size:19px;line-height:1.5}a{color:#075eaa;overflow-wrap:anywhere}header,article,nav,.category{background:white;border:1px solid #d9e2ec;border-radius:12px;padding:22px;margin-bottom:18px}.tags{display:flex;gap:10px;flex-wrap:wrap}.tags span{font-size:13px;background:#e6f1fc;padding:3px 10px;border-radius:6px}.meta{color:#536579;font-size:14px}dt{font-weight:bold;margin-top:10px}dd{margin-left:0}nav a{display:block;margin:5px 0}.jump a{display:inline-block;margin:4px 12px 4px 0}code{background:#f1f5f9;padding:2px 4px}@media print{body{background:white}article{break-inside:avoid}}'''
    page = f'''<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1"><title>我要看的论文题录 · 非合作目标与轨迹预测</title><style>{css}</style><main><header id="top"><h1>我要看的论文题录</h1><p>{date}更新 · {total}篇 · {len(catalog['categories'])}类</p><p><strong>Windows：解压整个阅读包，双击根目录 START_HERE.html。</strong>{offline}篇已有本地PDF；另{online}篇需联网或机构访问。本轮新增的是题录与在线入口，未下载的PDF不会标为离线全文。</p><p>非合作是输入信息的限制，不是四旋翼、飞机或导弹的同义词。每篇都标明任务、输入条件和核对证据；跟踪估计、未来预测和下游任务效果分开阅读。</p><p><a href="../docs/noncooperative_target_review_20261203.md">新增跨对象详细调研</a> · <a href="../docs/reading_plan_20261202.md">原13篇阅读计划</a> · <a href="../docs/related_work.md">中文Related Work</a> · <a href="../docs/related_work_en.md">English draft</a> · <a href="../docs/related_work.bib">BibTeX</a></p><p>新增优先线索：Singer → Huang → Verma（导数与隐状态）；Lu / Zang（物理与学习）；Schneider / PRISM（概率未来）。</p></header><nav><h2>按类别阅读</h2>'''
    for category in catalog['categories']:
        members = [p for p in papers if p['category']==category['id']]
        page += f'<a href="#{category["id"]}">{html.escape(category["title"])}（{len(members)}）</a>'
    page += '</nav>'
    md = [f'# 我要看的论文题录：{total}篇分类阅读', '', f'更新：{date}。Windows打开同目录[READING_LIST.html](READING_LIST.html)，或根目录START_HERE.html。', '',
          f'{offline}篇已有本地PDF，{online}篇需联网或机构访问。详细方法解释见[跨对象调研](../docs/noncooperative_target_review_20261203.md)。', '']
    directory_index = ['# 非合作目标分类阅读目录', '', '[统一HTML题录](../READING_LIST.html) · [完整题录](../READING_LIST.md)', '',
                       '每个子目录含README和Windows可双击的.url网络快捷方式；快捷方式不是离线PDF。原有PDF保持原位置。', '']
    number = 0
    for category in catalog['categories']:
        members = [p for p in papers if p['category']==category['id']]
        if not members: continue
        folder = root/'assets/paper/noncooperative'/category['id']; folder.mkdir(parents=True, exist_ok=True)
        category_md = ['# '+category['title'], '', '[返回统一题录](../../READING_LIST.html)', '']
        directory_index.append(f'- [{category["title"]}（{len(members)}篇）]({category["id"]}/README.md)')
        page += f'<section class="category" id="{category["id"]}"><h2>{html.escape(category["title"])}</h2><div class="jump">'
        for p in members: page += f'<a href="#{p["key"]}">{p["key"]}</a>'
        page += '</div></section>'
        md += ['## '+category['title'], '', '| 文献 / 完整题名 | 作者 / 年份 / 出处 | 任务 | 阅读入口 |', '| --- | --- | --- | --- |']
        for p in members:
            number += 1; key = p['key']; title = p['title']
            available = '已有本地PDF，可离线阅读' if any(local_pdf(l['url']) for l in p['links']) else '在线入口（需联网，部分需机构权限）'
            priority = '优先精读' if p['priority'] else '分类参考'
            links = []
            for link in p['links']:
                url = link['url'].replace('../paper/', '') if local_pdf(link['url']) else link['url']
                links.append(f'<a href="{html.escape(url,quote=True)}">{html.escape(link["label"])}</a>')
            page += f'''<article id="{key}"><div class="tags"><span>{number:02d} · {priority}</span><span>{html.escape(p['kind'])}</span><span>{available}</span></div><h3>{key} — {html.escape(title)}</h3><p class="meta">{html.escape(p['authors'].replace(' and ', '; '))}<br>{html.escape(p['venue'])} · {p['year']}</p><p>{' · '.join(links)}</p><dl>'''
            for label, field in [('方法思想','method'),('观测与状态条件','observations'),('导数怎样获得','derivatives'),('证据范围','evidence'),('适用边界','limitations'),('重点阅读','focus'),('阅读问题','questions')]:
                page += f'<dt>{label}</dt><dd>{inline(p[field])}</dd>'
            page += '</dl><p><a href="#top">返回分类索引</a></p></article>'
            mdlinks = '；'.join(f"[{l['label']}]({l['url'].replace('../paper/','') if local_pdf(l['url']) else l['url']})" for l in p['links'])
            md.append(f'| **{key}** — {title} | {p["authors"].replace(" and ","; ")}；{p["year"]}；{p["venue"]} | {priority}；{p["kind"]} | {mdlinks} |')
            category_md += ['## '+key+' — '+title, '', p['authors'].replace(' and ', '; ')+f'；{p["year"]}；{p["venue"]}。', '',
                            '**方法**：'+p['method'], '', '**输入**：'+p['observations'], '', '**导数**：'+p['derivatives'], '',
                            '**证据**：'+p['evidence'], '', '**边界**：'+p['limitations'], '',
                            f'[在统一题录中阅读](../../READING_LIST.html#{key}) · [原始来源]({p["links"][0]["url"]})', '']
            primary = next(l['url'] for l in p['links'] if l['url'].startswith('https://'))
            (folder/(key+'.url')).write_bytes(('[InternetShortcut]\r\nURL='+primary+'\r\n').encode('utf-8'))
        (folder/'README.md').write_text('\n'.join(category_md).rstrip()+'\n')
        md.append('')
    page += '</main></html>\n'
    (root/'assets/paper/READING_LIST.html').write_text(page.replace('</article>', '</article>\n').replace('</section>', '</section>\n'))
    (root/'assets/paper/READING_LIST.md').write_text('\n'.join(md).rstrip()+'\n')
    (root/'assets/paper/noncooperative/README.md').write_text('\n'.join(directory_index)+'\n')
    start = f'''<!doctype html><html lang="zh-CN"><meta charset="utf-8"><title>开始阅读论文</title><body style="max-width:900px;margin:60px auto;padding:24px;font:18px/1.8 'Microsoft YaHei',sans-serif"><h1>开始阅读论文</h1><p>{date}更新。在Windows解压整个文件夹后，用Edge或Chrome打开本页；阅读不需要Python或ROS。</p><h2><a href="assets/paper/READING_LIST.html">我要看的论文题录：{total}篇，{len(catalog['categories'])}类</a></h2><p>包括经典机动目标、弹道/再入、拦截相关预测、高超声速目标、数值微分、固定翼和混合空中目标，以及原有无人机文献。</p><p>{offline}篇本地PDF，{online}篇联网入口。assets/paper/noncooperative各分类目录含Windows可双击的.url快捷方式（需要联网）。</p><p><a href="assets/docs/noncooperative_target_review_20261203.md">跨对象详细调研</a> · <a href="assets/docs/related_work.md">中文正文</a> · <a href="assets/docs/related_work_en.md">英文正文</a> · <a href="assets/docs/related_work.bib">引用库</a></p><p><a href="assets/reports/baseline_formal_20261202/comparison.png">既有baseline评测图</a></p><p>Markdown文档可用VS Code阅读；训练权重与原始数据保留在Linux outputs目录。</p></body></html>\n'''
    (root/'START_HERE.html').write_text(start)
    return pdfs


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--zip', type=Path)
    args = parser.parse_args()
    catalog = json.loads((ROOT/'assets/paper/paper_catalog.json').read_text())
    pdfs = render(ROOT, catalog)
    if args.zip is None:
        args.zip = ROOT/'outputs'/('uav_reading_'+catalog['updated'].replace('-','')+'.zip')
    files = {ROOT/'START_HERE.html', ROOT/'assets/paper/README.md', ROOT/'assets/paper/READING_LIST.html', ROOT/'assets/paper/READING_LIST.md', ROOT/'assets/paper/paper_catalog.json', *pdfs}
    files.update(p for p in (ROOT/'assets/paper/noncooperative').rglob('*') if p.is_file())
    for folder, pattern in [('assets/docs','*.md'),('assets/docs','*.tex'),('assets/docs','*.bib'),('assets/plan','*.md')]:
        files.update((ROOT/folder).glob(pattern))
    files.update(p for p in (ROOT/'assets/reports').rglob('*') if p.is_file())
    files.add(ROOT/'src/predictor/learning/BENCHMARK_README.md')
    args.zip.parent.mkdir(parents=True, exist_ok=True)
    with ZipFile(args.zip, 'w', ZIP_DEFLATED) as archive:
        for file in sorted(files): archive.write(file,'uav_reading_'+catalog['updated'].replace('-','')+'/'+file.relative_to(ROOT).as_posix())
        if archive.testzip() is not None: raise ValueError('Corrupt reading archive')
    print(f'{len(catalog["papers"])} papers, {len(catalog["categories"])} categories, {len(pdfs)} local PDFs; ZIP: {args.zip}')

if __name__ == '__main__': main()
