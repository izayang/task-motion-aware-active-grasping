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
    names = {m: '旧视角评分' if 'gg_contact_' in m else '当前针对性视角评分' for m in methods}
    lines = ['# 部位核验放宽与五物体范围更新', '',
        '这是对已有执行记录的重新核验，没有重跑抓取。旧统计与原始日志保留不变；新规则用于今后的正式统计。', '',
        describe(metric), '',
        '锤子按用户要求退出后续实验范围，资产和历史结果保留。当前五类物体、13 种部位任务；下面只比较共同保留的 104 次完整记录，每组 52 次。', '',
        '| 方法 | 稳定抓起 | 旧规则：5 mm / 80% | 当前规则：手指尺度部位＋主要接触 |',
        '|---|---:|---:|---:|']
    for m, s in summary.items():
        lines.append(f"| {names[m]} | {s['pickups']}/{s['n']} | {s['old_part_successes']}/{s['n']} | {s['new_part_successes']}/{s['n']} |")
    lines += ['', '同一规则用于全部物体和两种评分方法。数值变化来自评价规则放宽，不表示算法或执行速度提升。执行器、网络、视角评分和在线碰撞设置未改动。', '',
        '| 物体 | 部位任务 | 旧视角评分：旧→新 | 当前评分：旧→新 |', '|---|---|---:|---:|']
    for t in tasks:
        cells = [f"{t['methods'][m]['old_part_successes']}/{t['methods'][m]['n']} → {t['methods'][m]['new_part_successes']}/{t['methods'][m]['n']}" for m in methods]
        lines.append(f"| {t['name']} | {t['task_name']} | {' | '.join(cells)} |")
    lines += ['', '## 判定改变的记录', '', '| 编号 | 方法 | 物体 / 部位 | 旧规则每指最差帧比例 | 新规则每指整段主要接触比例 |', '|---:|---|---|---|---|']
    for r in results:
        if r['old_part_success'] == r['new_part_success']:
            continue
        fractions = [' / '.join(f'{v:.1%}' for v in r[k]['criterion_force_fraction_by_finger'].values()) for k in ('old_audit', 'new_audit')]
        lines.append(f"| {r['trial']} | {names[r['method']]} | {r['object_name']} / {r['task_name']} | {' | '.join(fractions)} |")
    lines += ['', '## 复核方式', '',
        '距离计算使用接触日志中的原模型坐标点，以及预标注模型的允许表面；完整模型只用于抓取结束后的评价。',
        '先逐条重现原来的 5 mm / 80% 判定，再应用新规则；104 条记录的旧判定全部一致。没有按方法或物体分别调整阈值。', '',
        '```bash', 'source tools/env.sh', 'env -u PYTHONPATH -u PYTHONHOME OPENBLAS_NUM_THREADS=1 "$AG_ANALYSIS_PYTHON" scripts/part_grasp/review_contact_success.py \\',
        f'  --records {source.relative_to(REPO)} \\', f'  --output {args.output.resolve().relative_to(REPO)}', '```', '']
    (args.output / 'README.md').write_text('\n'.join(lines))
    print(json.dumps(summary, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
