#!/usr/bin/env python3
"""Build the offline/GitHub Pages portal. Requires Markdown>=3.4,<4."""
from __future__ import annotations

import argparse
import html
import json
from html.parser import HTMLParser
from pathlib import Path
import posixpath
import re
from urllib.parse import unquote, urlsplit

try:
    import markdown
    from markdown.extensions.toc import slugify_unicode
except ImportError:
    raise SystemExit('Install the docs dependency: python3 -m pip install -r scripts/portal/requirements.txt')

ROOT = Path(__file__).resolve().parents[1]
TEXT = {'.md', '.json', '.csv', '.txt', '.yaml', '.yml', '.bib', '.tex', '.py', '.cpp', '.hpp', '.h', '.sh', '.xml'}
IMAGES = {'.png', '.svg', '.jpg', '.jpeg', '.gif', '.webp'}


def portal_files(root=ROOT):
    """Project-owned material plus upstream documentation, never runtime outputs."""
    files = {root / 'README.md'}
    for folder in ('assets', 'src/predictor', 'src/visualize', 'scripts'):
        for p in (root / folder).rglob('*'):
            if not p.is_file() or any(x.startswith('.') or x in {'__pycache__', 'third_party', 'portal', 'tests', 'test'} for x in p.relative_to(root).parts):
                continue
            if p.suffix.lower() in TEXT | IMAGES | {'.html', '.pdf', '.zip', '.url'}:
                files.add(p)
    # The bundled simulator has many vendored library manuals; expose its own README.
    files.update(p for p in (root / 'src/ego-planner-swarm').rglob('*')
                 if p.is_file() and p.name.lower() == 'readme.md'
                 and not any(x in p.parts for x in ('ode', 'third_party')))
    return sorted(files)


def group(path):
    if path.startswith('assets/reports/'):
        return '实验与数据'
    if path.startswith('assets/paper/') or Path(path).suffix in {'.bib', '.tex'}:
        return '文献与引用'
    if path.startswith('assets/plan/'):
        return '历史计划'
    if path.startswith('assets/docs/'):
        return 'API 与方法' if path.endswith('predictors.html') else '研究文档'
    if Path(path).suffix.lower() == '.md':
        return '使用与复现'
    if Path(path).suffix in {'.yaml', '.json', '.xml'}:
        return '配置'
    return '源码与脚本'


def resolve_url(value, source):
    value = html.unescape(value)
    parsed = urlsplit(value)
    if parsed.scheme or parsed.netloc or value.startswith('#'):
        return value
    path = posixpath.normpath(posixpath.join(posixpath.dirname(source), unquote(parsed.path)))
    if path == 'index.html' and not parsed.query and parsed.fragment:
        return '#' + parsed.fragment
    return path + ('?' + parsed.query if parsed.query else '') + ('#' + parsed.fragment if parsed.fragment else '')


def rebase_links(rendered, source):
    return re.sub(r'\b(href|src)="([^"]*)"',
                  lambda m: m[1] + '="' + html.escape(resolve_url(m[2], source), quote=True) + '"', rendered)


def render_markdown(text, source):
    rendered = markdown.markdown(text, extensions=['tables', 'fenced_code', 'toc', 'sane_lists'],
                                 extension_configs={'toc': {'slugify': slugify_unicode}})
    return rebase_links(rendered, source)


class HTMLDocument(HTMLParser):
    """Extract the repository's generated main content for the portal reader."""

    def __init__(self, omit_header=False):
        super().__init__(convert_charrefs=False)
        self.in_main = False
        self.omit_header = omit_header
        self.omitted = None
        self.parts = []

    def handle_starttag(self, tag, attrs):
        if tag == 'main':
            self.in_main = True
        elif self.in_main and self.omitted is None:
            if (tag in {'script', 'style', 'iframe', 'nav', 'h1'}
                    or (self.omit_header and tag == 'header')
                    or ('id', 'empty') in attrs):
                self.omitted = tag
            else:
                self.parts.append(self.get_starttag_text())

    def handle_startendtag(self, tag, attrs):
        if self.in_main and self.omitted is None:
            self.parts.append(self.get_starttag_text())

    def handle_endtag(self, tag):
        if tag == 'main':
            self.in_main = False
        elif self.in_main and tag == self.omitted:
            self.omitted = None
        elif self.in_main and self.omitted is None:
            self.parts.append(f'</{tag}>')

    def handle_data(self, text):
        if self.in_main and self.omitted is None:
            self.parts.append(text)

    def handle_entityref(self, name):
        self.handle_data(f'&{name};')

    def handle_charref(self, name):
        self.handle_data(f'&#{name};')


class HTMLText(HTMLParser):
    """Index visible HTML text without base64 images, scripts or style sheets."""
    def __init__(self):
        super().__init__()
        self.skip = 0
        self.parts = []

    def handle_starttag(self, tag, attrs):
        if tag in {'script', 'style'}:
            self.skip += 1

    def handle_endtag(self, tag):
        if tag in {'script', 'style'}:
            self.skip -= 1

    def handle_data(self, text):
        if not self.skip:
            self.parts.append(text)


def build(root=ROOT, check=False):
    records = []
    for p in portal_files(root):
        path = p.relative_to(root).as_posix()
        suffix = p.suffix.lower()
        record = dict(path=path, title=p.name, group=group(path), kind=suffix[1:], size=p.stat().st_size)
        if suffix in TEXT:
            text = p.read_text(encoding='utf-8', errors='replace')
            record['text'] = text
            if suffix == '.md':
                heading = re.search(r'^#\s+(.+)', text, re.M)
                record['title'] = heading[1] if heading else p.name
                record['body'] = render_markdown(text, path)
        if suffix == '.html':
            html_source = p.read_text(encoding='utf-8')
            document = HTMLDocument(omit_header=path == 'assets/docs/predictors.html')
            document.feed(html_source)
            document.close()
            body = ''.join(document.parts).strip()
            title = re.search(r'<title>(.*?)</title>', html_source, re.S | re.I)
            if title:
                record['title'] = html.unescape(title[1])
            if body:
                record['body'] = rebase_links(body, path)
                parser = HTMLText()
                parser.feed(body)
                record['search'] = ' '.join(' '.join(parser.parts).split())
        records.append(record)
    catalog = json.loads((root / 'assets/paper/paper_catalog.json').read_text())
    offline_papers = sum(any(link['url'].startswith('../paper/') and link['url'].endswith('.pdf')
                             and (root / 'assets/paper' / link['url']).is_file()
                             for link in paper['links']) for paper in catalog['papers'])
    payload = dict(files=records, papers=len(catalog['papers']), categories=len(catalog['categories']),
                   offlinePapers=offline_papers)
    serialized = json.dumps(payload, ensure_ascii=False, separators=(',', ':')).replace('<', '\\u003c')
    template = (root / 'scripts/portal/template.html').read_text()
    page = template.replace('PORTAL_DATA_PLACEHOLDER', serialized)
    output = root / 'index.html'
    if check:
        if not output.is_file() or output.read_text(encoding='utf-8') != page:
            raise SystemExit(f'Portal needs regeneration: {output.name}')
    else:
        output.write_text(page, encoding='utf-8')
    print(f'Portal: {len(records)} resources, {sum(r["kind"] == "md" for r in records)} documents; {len(page.encode()):,} bytes')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--check', action='store_true', help='Fail when generated HTML is out of date')
    build(check=parser.parse_args().check)
