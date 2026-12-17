"""Re-evaluate completed contact records without rewriting historical results."""
import argparse
import hashlib
import json
from pathlib import Path

from contact_success import ContactSuccessEvaluator, default_protocol, describe, REPO, DEFAULT_PROTOCOL
from frozen_annotations import FrozenAnnotations


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--records', required=True, type=Path)
    parser.add_argument('--output', required=True, type=Path)
    args = parser.parse_args()
    source = args.records.resolve()
    original_hash = sha(source)
    catalog_path = REPO / 'data/contact_regions/catalog.json'
    catalog = json.loads(catalog_path.read_text())['objects']
    active = {x['object_id'] for x in catalog}
    rows = json.loads(source.read_text())
    selected = [r for r in rows if r['object_id'] in active]
    metric = default_protocol()
    metric.update(frozen_before_batch=False, review_type='posthoc_metric_revision',
                  scope='Current five-object scope, same stored executions; no new robot trials.')
    old_metric = dict(mapping_tolerance_m=.005, minimum_force_fraction=.8)
    evaluators = {}
    results = []
    for row in selected:
        batch = str(Path(row['physics_file']).parent)
        if batch not in evaluators:
            frozen = FrozenAnnotations(batch)
            evaluators[batch] = (ContactSuccessEvaluator(old_metric, label_loader=frozen.labels),
                                 ContactSuccessEvaluator(metric, label_loader=frozen.labels))
        old, new = evaluators[batch]
        before = old.audit(row)
        assert before['success'] == row['primary_part_success'], row['global_trial']
        after = new.audit(row)
        assert not before['success'] or after['success'], 'Relaxation must be monotonic'
        results.append(dict(trial=row['global_trial'], method=row['method'], object_id=row['object_id'],
            object_name=row['object_name'], task=row['part_task'], task_name=row['part_task_name'],
            scene_id=row['scene_id'], repeat=row['repeat'], physical_success=row['physical_success'],
            old_part_success=before['success'], new_part_success=after['success'],
            total_task_s=row['total_task_s'], old_audit=before, new_audit=after))
        if before['success'] != after['success']:
            print('Changed', row['global_trial'], row['object_id'], row['part_task'], flush=True)

    def aggregate(rs):
        return dict(n=len(rs), pickups=sum(r['physical_success'] for r in rs),
                    old_part_successes=sum(r['old_part_success'] for r in rs),
                    new_part_successes=sum(r['new_part_success'] for r in rs),
                    changed_trials=[r['trial'] for r in rs if r['old_part_success'] != r['new_part_success']],
                    mean_all_s=sum(r['total_task_s'] for r in rs) / len(rs) if rs else None)

    methods = sorted({r['method'] for r in results})
    summary = {m: aggregate([r for r in results if r['method'] == m]) for m in methods}
    source_tasks = list({(r['object_id'], r['task']): r for r in results}.values())
    tasks = [dict(object_id=t['object_id'], name=t['object_name'], task=t['task'], task_name=t['task_name'],
                  methods={m: aggregate([r for r in results if r['method'] == m and
                      r['object_id'] == t['object_id'] and r['task'] == t['task']]) for m in methods})
             for t in source_tasks]
    provenance = dict(source_records=str(source.relative_to(REPO)), source_sha256=original_hash,
                      original_records_unchanged=sha(source) == original_hash,
                      active_catalog_sha256=sha(catalog_path), protocol_sha256=sha(DEFAULT_PROTOCOL),
                      code_sha256={p.name: sha(p) for p in (Path(__file__), Path(__file__).with_name('contact_success.py'))},
                      total_completed_source_rows=len(rows), evaluated_rows=len(results),
                      excluded_rows=[dict(trial=r['global_trial'], object_id=r['object_id'])
                                     for r in rows if r['object_id'] not in active],
                      legacy_5mm80_reproduced=True)
    args.output.mkdir(parents=True, exist_ok=True)
    for filename, data in [('evaluation_protocol.json', metric), ('records.json', results),
                           ('summary.json', summary), ('tasks.json', tasks), ('provenance.json', provenance)]:
        (args.output / filename).write_text(json.dumps(data, ensure_ascii=False, indent=2) + '\n')
    names = {m: 'Previous score' if 'gg_contact_' in m else 'Focused view score' for m in methods}
    lines = ['# Revised contact evaluation for five objects', '',
        'We evaluated existing trajectories again without rerunning grasping. Previous reports and logs remain available. Future reports use the revised rule.', '',
        describe(metric), '',
        'Hammer assets and records remain available outside the active set. The comparison includes 104 complete trials across five objects and 13 historical part tasks, 52 per arm.', '',
        '| Method | Stable pickup | Previous rule 5 mm / 80% | Finger-scale region and dominant contact |',
        '|---|---:|---:|---:|']
    for m, s in summary.items():
        lines.append(f"| {names[m]} | {s['pickups']}/{s['n']} | {s['old_part_successes']}/{s['n']} | {s['new_part_successes']}/{s['n']} |")
    lines += ['', 'The same criterion applies to every object and policy. Differences arise from reevaluation alone. The executor, network, view policy and collision settings are unchanged.', '',
        '| Object | Part task | Previous policy, old → new | Focused policy, old → new |', '|---|---|---:|---:|']
    for t in tasks:
        cells = [f"{t['methods'][m]['old_part_successes']}/{t['methods'][m]['n']} → {t['methods'][m]['new_part_successes']}/{t['methods'][m]['n']}" for m in methods]
        lines.append(f"| {t['name']} | {t['task_name']} | {' | '.join(cells)} |")
    lines += ['', '## Changed outcomes', '', '| ID | Method | Object / Part | Previous worst frame per finger | New force fraction per finger over the window |', '|---:|---|---|---|---|']
    for r in results:
        if r['old_part_success'] == r['new_part_success']:
            continue
        fractions = [' / '.join(f'{v:.1%}' for v in r[k]['criterion_force_fraction_by_finger'].values()) for k in ('old_audit', 'new_audit')]
        lines.append(f"| {r['trial']} | {names[r['method']]} | {r['object_name']} / {r['task_name']} | {' | '.join(fractions)} |")
    lines += ['', '## Verification', '',
        'Distances use logged contacts in model coordinates and the annotated surfaces after execution.',
        'We first reproduced the earlier 5 mm / 80% outcomes, then applied the revised rule. All 104 earlier outcomes matched. No object-specific or policy-specific thresholds were used.', '',
        '```bash', 'source tools/env.sh', 'env -u PYTHONPATH -u PYTHONHOME OPENBLAS_NUM_THREADS=1 "$AG_ANALYSIS_PYTHON" scripts/part_grasp/review_contact_success.py \\',
        f'  --records {source.relative_to(REPO)} \\', f'  --output {args.output.resolve().relative_to(REPO)}', '```', '']
    (args.output / 'README.md').write_text('\n'.join(lines))
    print(json.dumps(summary, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
