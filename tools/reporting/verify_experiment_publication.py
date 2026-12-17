"""Verify the published 2000 + historical 1600 records using only stdlib.

No ROS, simulator, local raw-frame directory or analysis re-run is required.
Use --write to save publication_validation.json after all checks pass.
"""
import argparse
from collections import Counter
from datetime import datetime, timezone
import gzip
import hashlib
from html.parser import HTMLParser
import json
from pathlib import Path
import re
import statistics
from urllib.parse import unquote, urlsplit
from zipfile import ZipFile

ROOT = Path(__file__).resolve().parents[2]
NEW = ROOT / 'results/nightly2000_20261129'
OLD = ROOT / 'results/github_views_new_backend400_20261126/archive'


def read(p):
    return json.loads(p.read_text())


def digest(data):
    return hashlib.sha256(data).hexdigest()


class Links(HTMLParser):
    def __init__(self):
        super().__init__()
        self.links = []

    def handle_starttag(self, tag, attrs):
        self.links.extend(v for k, v in attrs if k in ('href', 'src') and v)


def original_files(manifest):
    """Check the English editions and recover the exact bytes in the original manifest."""
    index = NEW / 'provenance/english_files.json'
    if not index.exists():
        return {}  # A fresh export may have no translations.
    translations = read(index)
    hashes = translations['english_sha256']
    archive = index.with_name('original_publication.zip')
    assert digest(archive.read_bytes()) == translations['archive_sha256'], archive
    assert hashes.keys() <= {item['published'] for item in manifest['items']}
    originals = {}
    with ZipFile(archive) as source:
        assert sorted(source.namelist()) == sorted(hashes)
        for name, expected in hashes.items():
            assert digest((ROOT / name).read_bytes()) == expected, name
            originals[name] = source.read(name)
    return originals


def verify():
    manifest = read(NEW / 'publication_manifest.json')
    originals = original_files(manifest)

    def published_bytes(path):
        name = path.relative_to(ROOT).as_posix()
        return originals[name] if name in originals else path.read_bytes()

    full_records = {}
    view_data = None
    for item in manifest['items']:
        path = ROOT / item['published']
        data = published_bytes(path)
        assert len(data) == item['published_bytes'] and digest(data) == item['published_sha256'], path
        if item['encoding'] == 'gzip_parts':
            chunks = []
            for part in item['parts']:
                value = (ROOT / part['path']).read_bytes()
                assert len(value) == part['bytes'] and digest(value) == part['sha256'], part
                chunks.append(value)
            packed = b''.join(chunks)
            assert digest(packed) == item['compressed_sha256']
            data = gzip.decompress(packed)
        elif item['encoding'] == 'gzip':
            data = gzip.decompress(data)
        if item['encoding'] != 'html_link_relocation':
            assert len(data) == item['source_bytes'] and digest(data) == item['source_sha256'], item['source']
        if '/records/' in item['published']:
            rows = json.loads(data)
            assert len(rows) == len({r['case_id'] for r in rows}) == 400
            full_records[item['published'].replace('.json.download.json', '.json.gz')] = rows
        if item['source'].endswith('/results/view_decisions.json'):
            view_data = json.loads(data)
    assert len(full_records) == 9
    summary = read(NEW / 'results/summary.json')
    cases = read(NEW / 'results/cases.json')
    old_cases = read(OLD / 'analysis/cases.json')
    audit = read(NEW / 'configuration_audit.json')
    expected = {'voi_teammate': (315, 317), 'focused_teammate': (323, 325),
                'geometry_teammate': (325, 327), 'region_teammate': (316, 323), 'voi_current': (314, 318)}
    order = None
    groups = {}
    for arm, (strict, physical) in expected.items():
        rows = full_records[f'results/nightly2000_20261129/records/{arm}.json.gz']
        ids = [r['case_id'] for r in rows]
        if order is None:
            order = ids
        assert ids == order, arm
        assert {r['case_id'] for r in cases[arm]} == set(ids)
        assert len(cases[arm]) == len(view_data[arm]) == 400
        assert sum(bool(r['physical_success']) for r in rows) == physical
        assert sum(bool(r['physical_success']) for r in cases[arm]) == physical
        success = [r for r in cases[arm] if r['task_success']]
        assert len(success) == strict == summary['primary_table'][arm]['successes']
        mean = statistics.mean(r['search_time_s'] + r['grasp_time_s'] for r in success)
        assert abs(mean - summary['primary_table'][arm]['mean_s']) < 1e-9
        flags = {k: dict(Counter(json.dumps(r[k]) if k in r else 'ABSENT' for r in rows))
                 for k in ['observation_protocol', 'voi_early_stop', 'approach_occluder_soft_rank']}
        assert flags == audit['arms'][arm]['declared_values']
        registered_ids = set()
        for plan_info in audit['arms'][arm]['plan_files']:
            plan_path = NEW / plan_info['path']
            assert digest(published_bytes(plan_path)) == plan_info['sha256']
            plan_rows = read(plan_path)['trials']
            assert len(plan_rows) == plan_info['trials']
            record_by_case = {r['case_id']: r for r in rows}
            for row in plan_rows:
                registered_ids.add(row['case_id'])
                for k in flags:
                    assert (k in row) == (k in record_by_case[row['case_id']])
                    assert row.get(k) == record_by_case[row['case_id']].get(k)
            assert {r['case_id'] for r in plan_rows}.issubset(set(ids))
        assert registered_ids == set(ids)
        defers = sum(e.get('result') == 'early_stop_deferred_for_clearance' for r in rows for e in r['validation_trace'])
        recovers = sum(e.get('action') == 'voi_early_defer_to_full_window' for r in rows for e in r['feedback_trace'])
        assert defers == recovers == audit['arms'][arm]['clearance_deferred_events']
        groups[arm] = dict(n=400, strict=strict, physical=physical, strict_mean_s=mean, clearance_deferred_events=defers)
    for arm, count in dict(geometry=303, region=297, focused=321, coupled=301).items():
        rows = full_records[f'results/github_views_new_backend400_20261126/archive/records/{arm}.json.gz']
        assert [r['case_id'] for r in rows] == order
        assert sum(bool(r['physical_success']) for r in rows) == count
        assert len(old_cases[arm]) == 400 and sum(bool(r['physical_success']) for r in old_cases[arm]) == count
        groups['historical_' + arm] = dict(n=400, physical=count, strict='not independently certified by this historical report')
    assert read(NEW / 'results/validation.json')['valid']
    assert read(NEW / 'results/coverage_errors.json') == []
    assert sum(a['clearance_deferred_events'] for a in audit['arms'].values()) == 242
    files = [p for folder in [NEW, OLD] for p in folder.rglob('*') if p.is_file()]
    assert max(p.stat().st_size for p in files) < 95_000_000
    # Validate only published document links; absolute paths inside frozen JSON are provenance.
    checked = 0
    for p in [NEW / 'README.md', OLD / 'README.md', NEW / 'results/index.html', OLD / 'analysis/index.html']:
        if p.suffix == '.html':
            parser = Links(); parser.feed(p.read_text()); links = parser.links
        else:
            links = re.findall(r'\]\(([^)]+)\)', p.read_text())
        for link in links:
            part = urlsplit(link)
            if part.scheme or not part.path:
                continue
            target = (p.parent / unquote(part.path)).resolve()
            assert target.exists(), (p, link)
            checked += 1
    return dict(valid=True, checked_utc=datetime.now(timezone.utc).isoformat(), total_trials=3600,
                nightly2000_trials=2000, historical1600_trials=1600, groups=groups,
                english_files_verified=len(originals),
                source_byte_hashes_verified=True, compressed_parts_and_roundtrips_verified=True,
                frozen_plan_and_record_switches_verified=True, shared_400_case_order_verified=True,
                documents_local_links_checked=checked, exported_file_count=len(files),
                maximum_file_bytes=max(p.stat().st_size for p in files), raw_frame_files_uploaded=False,
                manifest_sha256=digest((NEW / 'publication_manifest.json').read_bytes()))


if __name__ == '__main__':
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--write', action='store_true')
    args = ap.parse_args()
    result = verify()
    text = json.dumps(result, ensure_ascii=False, indent=2) + '\n'
    if args.write:
        (NEW / 'publication_validation.json').write_text(text)
    print(text)
