"""Publish existing experiment outputs without rerunning simulations or analysis.

Run from any checkout: python tools/reporting/export_nightly2000_archive.py
  --source-root /path/to/frozen/active_grasp_project
  --teammate-root /path/to/frozen/teammate-checkout
The destination is this script's repository. Large JSON is losslessly gzipped.
"""
import argparse
from collections import Counter
from datetime import datetime, timezone
import gzip
import hashlib
import json
from pathlib import Path
import shutil

ROOT = Path(__file__).resolve().parents[2]
NEW_NAME = 'nightly2000_20261129'
OLD_NAME = 'github_views_new_backend400_20261126'
FLAGS = ['observation_protocol', 'voi_early_stop', 'approach_occluder_soft_rank']


def read(p):
    return json.loads(p.read_text())


def write(p, value):
    p.parent.mkdir(parents=True, exist_ok=True)
    p.write_text(json.dumps(value, ensure_ascii=False, indent=2) + '\n')


def sha(p):
    h = hashlib.sha256()
    with p.open('rb') as f:
        for b in iter(lambda: f.read(1024 * 1024), b''):
            h.update(b)
    return h.hexdigest()


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--source-root', type=Path, required=True)
    ap.add_argument('--teammate-root', type=Path, required=True)
    args = ap.parse_args()
    source, team = args.source_root.resolve(), args.teammate_root.resolve()
    out = source / 'outputs'
    first = out / 'lizi_voi_v3_repro400_20261129'
    four = out / 'lizi_backend_views1600_20261129'
    extra = out / 'lizi_score_current400_20261129'
    old = out / OLD_NAME
    new_dest = ROOT / 'results' / NEW_NAME
    old_dest = ROOT / 'results' / OLD_NAME / 'archive'
    assert read(extra / 'results/delivery_validation.json')['valid'] is True
    assert read(extra / 'results/validation.json')['all_2000_records_present'] is True
    assert read(old / 'batch_status.json')['completed_trials'] == 1600
    arms = {'voi_teammate': first, **{m + '_teammate': four / m for m in ['focused', 'geometry', 'region']}, 'voi_current': extra}
    publications = []

    def copy(src, dst, compress=False):
        dst.parent.mkdir(parents=True, exist_ok=True)
        if compress:
            with src.open('rb') as inp, dst.open('wb') as raw:
                with gzip.GzipFile(filename='', fileobj=raw, mode='wb', mtime=0, compresslevel=6) as packed:
                    shutil.copyfileobj(inp, packed, 1024 * 1024)
        else:
            shutil.copyfile(src, dst)
        alias = ('source/' + str(src.relative_to(source))) if src.is_relative_to(source) else 'teammate/' + str(src.relative_to(team))
        item = dict(source=alias, source_bytes=src.stat().st_size, source_sha256=sha(src),
                                 published=str(dst.relative_to(ROOT)), encoding='gzip' if compress else 'identity',
                                 published_bytes=dst.stat().st_size, published_sha256=sha(dst))
        if compress and dst.stat().st_size > 45_000_000:
            parts = []
            with dst.open('rb') as stream:
                i = 0
                while data := stream.read(45_000_000):
                    i += 1
                    part = dst.with_name(dst.name + f'.part{i:03d}')
                    part.write_bytes(data)
                    parts.append(dict(path=str(part.relative_to(ROOT)), bytes=len(data), sha256=sha(part)))
            index = dst.with_name(dst.name.removesuffix('.gz') + '.download.json')
            write(index, dict(encoding='gzip stream split into ordered binary parts', source_sha256=item['source_sha256'],
                             compressed_sha256=item['published_sha256'], parts=[dict(file=Path(p['path']).name, bytes=p['bytes'], sha256=p['sha256']) for p in parts],
                             restore=f'cat {dst.name}.part* | gzip -dc > {src.name}'))
            item.update(encoding='gzip_parts', parts=parts, compressed_sha256=item['published_sha256'],
                        published=str(index.relative_to(ROOT)), published_sha256=sha(index), published_bytes=index.stat().st_size)
            dst.unlink()  # Only this newly generated export; source data is never removed.
        assert (ROOT / item['published']).stat().st_size < 95_000_000
        publications.append(item)

    # Preserve every analyzed field, including the final strict-success presentation.
    for src in sorted((extra / 'results').iterdir()):
        if src.is_file():
            compress = src.stat().st_size > 80_000_000
            copy(src, new_dest / 'results' / (src.name + ('.gz' if compress else '')), compress)
    # Only the HTML download link changes; numerical results remain byte-identical.
    html = new_dest / 'results/index.html'
    html.write_text(html.read_text().replace('href="view_decisions.json"', 'href="view_decisions.json.download.json"').replace('>view_decisions.json<', '>view_decisions.json (split archive)<'))
    for item in publications:
        if item['published'].endswith('/results/index.html'):
            item.update(encoding='html_link_relocation', published_sha256=sha(html), published_bytes=html.stat().st_size,
                        transformation='view_decisions.json download link points to lossless gzip parts index')
    for name in ['source_restoration.json', 'offline_analysis_revision_001.json', 'offline_presentation_revision_001.json',
                 'reporting_policy_amendment_20261130.json', 'preflight_validation.json', 'case_order.json']:
        copy(extra / name, new_dest / name)
    for label, src in [('first400', first), ('shared1600', four), ('score_current400', extra)]:
        for name in ['registration.json', 'fairness.json', 'source_restoration.json', 'batch_status.json',
                     'infrastructure_repair_001.json', 'registration.before_checkpoint_repair.json']:
            if (src / name).exists():
                copy(src / name, new_dest / 'provenance' / label / name)
    for src in sorted((extra / 'offline_revision_001').iterdir()):
        if src.is_file():
            copy(src, new_dest / 'provenance/offline_revision_001' / src.name)
    for src in sorted(out.glob('*lizi*.py')):
        copy(src, new_dest / 'source_snapshots/outputs' / src.name)
    for name in ['analyze_all_coupled_ablations_20261125.py', 'analyze_backend_execution400_20261128.py']:
        copy(out / name, new_dest / 'source_snapshots/outputs' / name)
    for src in sorted((out / 'lizi_score_on_current_20261129').iterdir()):
        if src.is_file():
            copy(src, new_dest / 'source_snapshots/outputs/lizi_score_on_current_20261129' / src.name)

    audit = dict(audited_utc=datetime.now(timezone.utc).isoformat(), total_cases=2000,
                 method='Read every registered/executed plan, completed trial record and exact frozen source; no simulation rerun.',
                 teammate_commit='0084d3b54b0315eb3779449222ebe975baea7cfd',
                 current_backend_commit='3bc7cfcd273dab02629aeff19af9e4326e5ee7fd', arms={}, source_evidence=[])
    evidence_paths = ['scripts/part_grasp/run_trials.py', 'src/active_grasp/feedback_controller.py',
                      'src/active_grasp/observed_motion_selection.py', 'src/active_grasp/graspgen_policy.py']
    for label, base, registration, key in [('teammate', team, first, 'runtime_source_sha256'), ('current', source, extra, 'source_sha256')]:
        registered = read(registration / 'registration.json')[key]
        for rel in evidence_paths:
            src = base / rel
            assert sha(src) == registered[rel], (label, rel, 'not registered source')
            copy(src, new_dest / 'configuration_sources' / label / rel)
            audit['source_evidence'].append(dict(backend=label, path=rel, sha256=sha(src), registration_match=True))
        if label == 'current':
            assert all(flag not in (base / rel).read_text() for flag in FLAGS for rel in evidence_paths)

    for arm, src in arms.items():
        rows = read(src / 'trial_records.json')
        assert len(rows) == len({r['case_id'] for r in rows}) == 400
        copy(src / 'trial_records.json', new_dest / 'records' / (arm + '.json.gz'), True)
        plan_paths = sorted(src.glob('to_*/experiment_plan.json')) if arm != 'voi_current' else [src / 'registered/experiment_plan.json']
        plan_paths += sorted({Path(r['recording_directory']) / 'experiment_plan.json' for r in rows})
        plans = []
        for plan_path in dict.fromkeys(plan_paths):
            plan = read(plan_path)
            plan_rows = plan['trials']
            for row in plan_rows:
                expected = {FLAGS[0]: 'voi_g4', FLAGS[1]: True, FLAGS[2]: True} if arm != 'voi_current' else {}
                assert {k: row[k] for k in FLAGS if k in row} == expected
            dst = new_dest / 'plans' / arm / plan_path.relative_to(src)
            copy(plan_path, dst)
            plans.append(dict(path=str(dst.relative_to(new_dest)), sha256=sha(plan_path), trials=len(plan_rows)))
            for fn in ['evaluation_protocol.json', 'protocol.json', 'effective_parameters.json']:
                if (plan_path.parent / fn).exists():
                    copy(plan_path.parent / fn, dst.parent / fn)
        event_rows = []
        for r in rows:
            expected = {FLAGS[0]: 'voi_g4', FLAGS[1]: True, FLAGS[2]: True} if arm != 'voi_current' else {}
            assert {k: r[k] for k in FLAGS if k in r} == expected
            val = [e for e in r.get('validation_trace', []) if e.get('result') == 'early_stop_deferred_for_clearance']
            feedback = [e for e in r.get('feedback_trace', []) if e.get('action') == 'voi_early_defer_to_full_window']
            assert len(val) == len(feedback)
            for v, f in zip(val, feedback):
                assert v['frame'] == f['frame']
                assert f['resume_at_frame'] == max(f['frame'] + 2, r['stability_window'])
                assert len(r['observation_trace']) >= f['resume_at_frame']
                later = [e['frame'] for e in r['validation_trace'] if e['frame'] > v['frame']]
                assert all(frame >= f['resume_at_frame'] for frame in later)
                event_rows.append(dict(case_id=r['case_id'], global_trial=r['global_trial'], frame=f['frame'],
                                      resume_at_frame=f['resume_at_frame'], total_frames=len(r['observation_trace']),
                                      subsequent_validation_frames=later, final_stop_reason=r['stop_reason']))
        a = dict(n=400, declared_values={k:dict(Counter(json.dumps(r[k]) if k in r else 'ABSENT' for r in rows)) for k in FLAGS},
                 plan_files=plans, clearance_deferred_cases=len({e['case_id'] for e in event_rows}),
                 clearance_deferred_events=len(event_rows), matching_recovery_events=len(event_rows),
                 all_deferred_reached_resume_frame=True, deferred_events=event_rows,
                 resume_histogram=dict(Counter(str(e['resume_at_frame']) for e in event_rows)))
        if arm == 'voi_current':
            a['effective_behavior'] = 'All three fields ABSENT; frozen current backend does not implement these teammate switches. Adapter rejects a truthy voi_early_stop. VOI score only; existing 12-frame history and bounded recovery retained.'
        else:
            a['effective_behavior'] = 'configure assigns voi_g4 / true / true independently; early clearance rejection routes through VOI recovery to max(frame + 2, T=12).'
        audit['arms'][arm] = a
    audit['conclusion'] = 'No early-stop-enabled/non-voi_g4 hybrid arm was run in this 2000. All 242 observed clearance deferrals were recovered. This resolves this switch concern, not a claim of universal correctness.'
    audit['counterfactual'] = 'In teammate source, early_only validation can emit early_stop_deferred_for_clearance when voi_early_stop=true before T and no history-stable candidate exists. Without voi_g4, begin_candidate_recovery does not handle that reason; search can return None. That combination was not used here.'
    write(new_dest / 'configuration_audit.json', audit)
    print('configuration audit:', {a:v['clearance_deferred_events'] for a,v in audit['arms'].items()}, flush=True)

    # Existing 1600 release stays untouched; append its complete original data archive.
    for src in sorted((old / 'results').iterdir()):
        if src.is_file():
            copy(src, old_dest / 'analysis' / src.name)
    for name in ['registration.json', 'fairness.json', 'case_order.json', 'source_restoration.json', 'batch_status.json', 'selection.json', 'backend_installation.json']:
        if (old / name).exists():
            copy(old / name, old_dest / 'provenance' / name)
    for arm in ['geometry', 'region', 'focused', 'coupled']:
        src = old / arm
        rows = read(src / 'trial_records.json')
        assert len(rows) == len({r['case_id'] for r in rows}) == 400
        copy(src / 'trial_records.json', old_dest / 'records' / (arm + '.json.gz'), True)
        for name in ['experiment_plan.json', 'protocol.json', 'effective_parameters.json', 'source_verification_after_run.json', 'state_recordings.json', 'simulation_audit.json']:
            if (src / name).exists():
                copy(src / name, old_dest / 'plans' / arm / name)
    manifest = dict(schema_version=1, exported_utc=datetime.now(timezone.utc).isoformat(),
                    total_trials=3600, nightly2000=2000, historical1600=1600,
                    source_roots={'source': str(source), 'teammate': str(team)},
                    path_policy='Absolute paths inside frozen JSON are provenance/local file locators, not GitHub download links. Identity and gzip exports retain original bytes.',
                    raw_frame_files_uploaded=False,
                    excluded='Depth/label/pose NPZ, physics JSONL, per-frame backend/part trace files, model weights, cache and live ROS logs are not uploaded; retain local originals. Recording inventory identifies raw files; full aggregated trial records and view decisions ARE uploaded.',
                    items=publications)
    write(new_dest / 'publication_manifest.json', manifest)
    print('published files',len(publications),'bytes',sum(x['published_bytes'] for x in publications), flush=True)


if __name__ == '__main__':
    main()
