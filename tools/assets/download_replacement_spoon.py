"""Download the replacement spoon from Poly Haven, keeping source checksums."""
import hashlib
import json
import urllib.request
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
DEST = ROOT / 'data/contact_regions/raw/polyhaven_wooden_spoon'
HEADERS = {'User-Agent': 'ME4670J-ContactRegionReview/1.0 (course research)'}


def get(url):
    with urllib.request.urlopen(urllib.request.Request(url, headers=HEADERS), timeout=60) as r:
        return r.read()


def main():
    DEST.mkdir(parents=True, exist_ok=True)
    for kind in ('info', 'files'):
        (DEST / f'{kind}.json').write_bytes(get(f'https://api.polyhaven.com/{kind}/wooden_spoon'))
    entry = json.loads((DEST / 'files.json').read_text())['gltf']['1k']['gltf']
    items = {'wooden_spoon_1k.gltf': entry, **entry['include']}
    files = []
    for name, metadata in items.items():
        relative = Path(name)
        if relative.is_absolute() or '..' in relative.parts:
            raise ValueError(name)
        data = get(metadata['url'])
        assert hashlib.md5(data).hexdigest() == metadata['md5'], name
        target = DEST / relative
        target.parent.mkdir(parents=True, exist_ok=True)
        target.write_bytes(data)
        files.append(dict(path=name, url=metadata['url'], bytes=len(data),
                          sha256=hashlib.sha256(data).hexdigest()))
        print(name, len(data), flush=True)
    (DEST / 'provenance.json').write_text(json.dumps(dict(
        object_id='polyhaven_wooden_spoon', title='Wooden Spoon', author='Ronnie Barter',
        source_url='https://polyhaven.com/a/wooden_spoon', license='CC0-1.0',
        license_url='https://polyhaven.com/license', downloaded='2026-11-17',
        files=files), indent=2) + '\n')


if __name__ == '__main__':
    main()
