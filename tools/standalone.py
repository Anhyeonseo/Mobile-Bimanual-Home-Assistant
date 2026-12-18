"""Refresh the offline records and bundle the tracker with its reviewed evidence."""
import argparse
import base64
import json
from pathlib import Path
import re
from publish import ROOT, files


def inline_json(data):
    return json.dumps(data, ensure_ascii=False).replace('<', r'\u003c')


def snapshot(html, records):
    start = '<script id="seed" type="application/json">'
    before, rest = html.split(start, 1)
    _, after = rest.split('</script>', 1)
    return before + start + inline_json(records) + '</script>' + after


def bundle(html, contents):
    mime = {'.jpg': 'image/jpeg', '.png': 'image/png', '.mp4': 'video/mp4',
            '.json': 'application/json', '.csv': 'text/csv'}
    assets = {}
    for name, item in contents.items():
        ext = Path(name).suffix
        if name.startswith('evidence/') and ext in mime:
            encoded = item['content']
            if item.get('encoding') != 'base64':
                encoded = base64.b64encode(encoded.encode()).decode()
            assets[name] = f'data:{mime[ext]};base64,{encoded}'
    css = contents['assets/page.css']['content']
    html = html.replace('<link rel="stylesheet" href="assets/page.css">', '<style>\n'+css+'</style>')
    for name in ('markdown-it.min.js', 'page.js'):
        source = contents['assets/'+name]['content']
        if re.search(r'</script', source, re.I):
            raise ValueError('Unexpected script close in ' + name)
        if name == 'markdown-it.min.js':
            source = '/*\n' + contents['assets/markdown-it.LICENSE.txt']['content'] + '*/\n' + source
        else:
            source = 'window.trackerFiles=' + inline_json(assets) + ';\n' + source
        html = html.replace(f'<script src="assets/{name}"></script>', '<script>\n'+source+'\n</script>')
    return html


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--update-seed', action='store_true',
                        help='Update the embedded experiment records in index.html')
    parser.add_argument('--output', type=Path, help='Write a self-contained HTML copy outside this checkout')
    args = parser.parse_args()
    if not args.update_seed and not args.output:
        parser.error('Specify --output or --update-seed')
    if args.output and (args.output.suffix != '.html' or ROOT in args.output.resolve().parents):
        parser.error('Choose an HTML file outside the tracker checkout')
    contents = {entry['path']: entry for entry in files()}
    records = [json.loads(item['content']) for name, item in contents.items()
               if name.startswith('_data/records/')]
    html = snapshot(contents['index.html']['content'], records)
    if args.update_seed:
        (ROOT / 'index.html').write_text(html, encoding='utf-8')
    if args.output:
        args.output.write_text(bundle(html, contents), encoding='utf-8')


if __name__ == '__main__':
    main()
