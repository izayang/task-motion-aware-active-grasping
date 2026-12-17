"""Build the same source/data into a compact inline contact-region reviewer."""
import argparse
import html
import re
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', type=Path,
                        default=ROOT/'data/contact_regions/review/contact-region-review.html')
    args = parser.parse_args()
    source = (Path(__file__).with_name('contact-region-review.template.html')).read_text()
    data = json.loads((ROOT/'data/contact_regions/review/meshes.json').read_text())
    active = {x['object_id'] for x in json.loads((ROOT/'data/contact_regions/catalog.json').read_text())['objects']}
    data['objects'] = [x for x in data['objects'] if x['id'] in active]
    assert {x['id'] for x in data['objects']} == active
    text = source.replace('__CONTACT_MODEL_DATA__', json.dumps(data, ensure_ascii=False, separators=(',', ':')))
    assert len(text.encode()) < 1_000_000
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(text)
    # Keep the checked-in browser entry in sync, retaining its theme/sandbox wrapper.
    standalone = ROOT / 'data/contact_regions/review/index.html'
    if args.output.resolve() == (standalone.parent / 'contact-region-review.html').resolve():
        wrapper = standalone.read_text()
        match = re.search(r'data-srcdoc="([^"]*)"', wrapper)
        if match is None:
            raise ValueError('Standalone reviewer wrapper is missing data-srcdoc')
        inner = html.unescape(match.group(1))
        start = inner.index('<div id="contact-region-review">')
        data_end = inner.index('</script>', inner.index('<script type="application/json" id="cr-data">')) + len('</script>')
        component_end = inner.index('</script>', inner.index('<script>', data_end)) + len('</script>')
        inner = inner[:start] + text + inner[component_end:]
        standalone.write_text(wrapper[:match.start(1)] + html.escape(inner, quote=True) + wrapper[match.end(1):])
        print('Updated standalone', standalone)
    print(args.output, len(text.encode()), 'bytes')


if __name__ == '__main__':
    main()
