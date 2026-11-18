"""Build the same source/data into a compact inline contact-region reviewer."""
import argparse
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', type=Path,
                        default=ROOT/'data/contact_regions/review/contact-region-review.html')
    args = parser.parse_args()
    source = (ROOT/'tools/contact-region-review.template.html').read_text()
    data = json.loads((ROOT/'data/contact_regions/review/meshes.json').read_text())
    assert len(data['objects']) == 6
    text = source.replace('__CONTACT_MODEL_DATA__', json.dumps(data, ensure_ascii=False, separators=(',', ':')))
    assert len(text.encode()) < 1_000_000
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(text)
    print(args.output, len(text.encode()), 'bytes')


if __name__ == '__main__':
    main()
