"""Check documentation links, media and saved benchmark inputs without ROS."""

from collections import Counter
from hashlib import sha256
from html import unescape
import json
from pathlib import Path
import re
from urllib.parse import unquote, urlsplit


ROOT = Path(__file__).resolve().parents[1]
BENCHMARK = ROOT / 'benchmarks/occlusion'
MEDIA = ROOT / 'docs/media'


def require(condition, message):
    if not condition:
        raise ValueError(message)


def read(path):
    return json.loads(path.read_text(encoding='utf-8'))


def check_links():
    docs = [ROOT / 'README.md', ROOT / 'THIRD_PARTY.md']
    for directory in ('docs', 'results', 'benchmarks', 'data/contact_regions', 'baseline'):
        for page in (ROOT / directory).rglob('*.md'):
            if not {'ActiveNGF', 'active_grasp', 'GCNGrasp-VP'}.intersection(page.parts):
                docs.append(page)
    count = 0
    for page in docs:
        text = page.read_text(encoding='utf-8')
        urls = re.findall(r'\]\(([^)\s]+)\)', text)
        urls.extend(re.findall(r'(?:href|src)="([^"]+)"', text))
        for url in urls:
            parts = urlsplit(url)
            if parts.scheme or not parts.path:
                continue
            path = (page.parent / unquote(parts.path)).resolve()
            require(path.exists(), f'Broken link in {page.relative_to(ROOT)} to {url}')
            count += 1
    print(f'Checked {count} local links across {len(docs)} documents.')


def check_media():
    with (MEDIA / 'mug-handle.gif').open('rb') as stream:
        require(stream.read(6) in (b'GIF87a', b'GIF89a'), 'Invalid demo GIF')
    with (MEDIA / 'active-grasping.mp4').open('rb') as stream:
        require(stream.read(12)[4:8] == b'ftyp', 'Invalid demo MP4')
    count = 0
    for manifest in (MEDIA / 'archive').glob('*/manifest.json'):
        for clip in read(manifest):
            path = manifest.parent / clip['local_file']
            require(sha256(path.read_bytes()).hexdigest() == clip['sha256'], path)
            count += 1
    require(count == 11, f'Expected 11 archived clips, found {count}')
    print('Checked demo headers and all 11 replay hashes.')


def check_inputs():
    for name, expected in read(BENCHMARK / 'checksums.json').items():
        require(sha256((BENCHMARK / name).read_bytes()).hexdigest() == expected, name)
    for name, sizes in [('single100', (33, 33, 34)), ('multi50', (16, 17, 17)),
                        ('multi400', (133, 133, 134))]:
        trials = read(BENCHMARK / f'{name}.json')['trials']
        require(len({t['case_id'] for t in trials}) == len(trials) == sum(sizes), name)
        bands = Counter(t['band'] for t in trials)
        require(tuple(bands[k] for k in ('light', 'moderate', 'heavy')) == sizes, name)
    tasks = Counter((t['object_id'], t['part_task']) for t in trials)
    require(len(tasks) == 10 and set(tasks.values()) == {40}, 'Unbalanced multi400 tasks')
    viewer = (ROOT / 'data/contact_regions/review/index.html').read_text(encoding='utf-8')
    inner = unescape(re.search(r'data-srcdoc="([^"]*)"', viewer)[1])
    payload = re.search(r'<script type="application/json" id="cr-data">(.*?)</script>', inner, re.S)
    objects = json.loads(payload[1])['objects']
    regions = {(obj['id'], task['id']): task['allowed_parts']
               for obj in objects for task in obj['tasks']}
    require(set(regions) == set(tasks), 'Viewer tasks differ from multi400')
    for trial in trials:
        task = trial['object_id'], trial['part_task']
        require(regions[task] == trial['allowed_parts'], f'Viewer labels differ for {task}')
    print('Checked 550 registered cases and 10 tasks in the interactive viewer.')


if __name__ == '__main__':
    check_inputs()
    check_media()
    check_links()
