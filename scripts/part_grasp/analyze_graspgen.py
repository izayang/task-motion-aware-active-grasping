"""Full-system outcomes, with actual part contacts audited only after execution."""
import argparse,hashlib,json,sys
from collections import Counter
from pathlib import Path
import numpy as np

ROOT=Path(__file__).resolve().parents[2];REPO=ROOT
sys.path.insert(0,str(REPO/'scripts/contact_smoke'))
from analyze import audit_contacts
from contact_success import ContactSuccessEvaluator, describe, primary_success
from frozen_annotations import FrozenAnnotations

NAMES={
 'execution_baseline':'Visible obstacle checks + first feasible grasp',
 'execution_recovery':'Stable alternatives after failure, fewer retries',
 'execution_duration':'Same candidates ranked by estimated action time',
 'vgn_region':'VGN + Part region NBV',
 'gg_diffusion_region':'GraspGen Standard sampling + region NBV',
 'gg_part_region':'GraspGen Part-guided sampling + region NBV',
 'gg_part_contact':'GraspGen + contact evidence NBV',
 'gg_part_geometry':'GraspGen + geometry NBV',
 'gg_region_retry':'Region NBV + planning fallback',
 'gg_contact_retry':'Contact NBV + planning fallback',
 'gg_verify_retry':'Predicted contact verification + fallback',
 'gg_contact_complete':'Contact NBV + full approach + fallback',
 'gg_region_complete':'Region NBV + full approach + fallback',
 'gg_verify_complete':'Contact verification + full approach + fallback',
 'gg_contact_feedback':'Contact NBV + approach feedback',
 'gg_region_feedback':'Region NBV + approach feedback',
 'gg_verify_feedback':'Contact verification + approach feedback',
 'vgn_region_feedback':'VGN + Region NBV + approach feedback',
 'gg_contact_nomap':'GraspGen Contact NBV + no grasp scene',
 'gg_region_nomap':'GraspGen Region NBV + same executor',
 'gg_verify_nomap':'Contact verification + same executor',
 'vgn_region_nomap':'VGN Region NBV + same executor',
 'gg_contact_support_nomap':'Contact NBV + observed table penalty',
 'gg_contact_support_best_nomap':'Contact NBV + table penalty + stable selection',
 'gg_contact_support_best_fast_nomap':'Baseline + faster contact scoring',
 'gg_focus_support_best_fast_nomap':'Faster scoring + part scale and weaker finger evidence',
 'gg_fix_support_best_fast_nomap':'Table estimation and retry fix',
 'gg_observed_support_best_fast_feedback':'Table fix + visible obstacles + palm checks',
 'gg_obstacles_support_best_fast_feedback':'Known table + visible obstacle checks',
 'gg_path_support_best_fast_nomap':'Focused scoring + sparse path samples',
}


def main():
 p=argparse.ArgumentParser();p.add_argument('run',type=Path);a=p.parse_args()
 base=a.run.resolve();out=base/'analysis';out.mkdir(exist_ok=True)
 rows=json.loads((base/'trial_records.json').read_text())
 meta={m['trial']+1:m for m in json.loads((base/'state_recordings.json').read_text())}
 metric_path=base/'evaluation_protocol.json'
 metric=json.loads(metric_path.read_text()) if metric_path.exists() else None
 if metric is not None:
    protocol=json.loads((base/'protocol.json').read_text())
    assert hashlib.sha256(metric_path.read_bytes()).hexdigest()==protocol['evaluation_protocol_sha256']
 annotations=FrozenAnnotations(base)
 evaluator=ContactSuccessEvaluator(metric, label_loader=annotations.labels) if metric is not None else None
 results=[]
 for row in rows:
    trial=row['global_trial'];record=meta[trial]
    physics_file=base/record['physics_file'];state_file=base/record['state_file']
    physics=[json.loads(line) for line in physics_file.read_text().splitlines()]
    audit=audit_contacts(row,physics,annotation_provider=annotations)
    success=bool(audit['tasks'][row['part_task']]['posthoc_compatible_success'])
    trace=json.loads((base/f'part_trace_{trial:02d}.json').read_text())
    backend=json.loads((base/f'backend_trace_{trial:02d}.json').read_text())
    if success:reason='Stable pickup with both fingers verified'
    elif row['physical_success']:
        reason='Pickup with unresolved contact labels' if audit['unknown_contacts'] else 'Pickup with contact on a disallowed part'
    elif not row['validation_trace']:reason='No stable, reachable part grasp found. Reason '+row['stop_reason']
    elif row['official']['result']=='succeeded':reason='The executor reported success without a verified stable lift'
    elif row['official']['result'] in ('maximum_observations','search_wall_limit','maximum_decisions'):
        reason='No executable part grasp after planning feedback. Reason '+row['official']['result']
    else:reason='Execution phase '+row['official']['result']
    first_stable=next((x['frame'] for x in row['observation_trace'] if x['stable']),None)
    results.append(dict(row,task_success=success,contact_audit=audit,failure_reason=reason,
        total_task_s=sum(row['official'].get(k,0) for k in ('search_time','grasp_time')),
        source_state_file=str(state_file),state_sha256=hashlib.sha256(state_file.read_bytes()).hexdigest(),
        physics_file=str(physics_file),semantic_first=trace[0],semantic_last=trace[-1],
        max_visible_allowed_pixels=max(t['visible_allowed_pixels'] for t in trace),
        first_stable_frame=first_stable,view_decisions=len(row['path_decisions']),
        backend_calls=len(backend),backend_total_s=sum(t['wall_s'] for t in backend),
        max_compatible_quality=max((t.get('max_compatible_quality') or 0 for t in trace),default=0),
        max_candidates=max(t['candidate_count'] for t in row['observation_trace']),
        final_grasp_result=row['official']['result']))
    item=results[-1]
    if evaluator is not None:
        item['primary_contact_audit']=evaluator.audit(item)
        item['primary_part_success']=item['primary_contact_audit']['success']
        item['legacy_strict_failure_reason']=reason
        if item['primary_part_success']:reason='Stable pickup with part audit passed'
        elif row['physical_success']:reason='Pickup without sufficient allowed contact on both fingers'
        item['failure_reason']=reason
    print(trial,row['method'],row['part_task'],row['scene_id'],row['physical_success'],primary_success(item),reason,flush=True)
 (out/'records.json').write_text(json.dumps(results,ensure_ascii=False,indent=2)+'\n')
 summary={}
 for method in dict.fromkeys(r['method'] for r in results):
    group=[r for r in results if r['method']==method]
    summary[method]=dict(trials=len(group),pickups=sum(r['physical_success'] for r in group),
        task_successes=sum(r['task_success'] for r in group),
        primary_part_successes=sum(primary_success(r) for r in group),
        mean_task_seconds=float(np.mean([r['total_task_s'] for r in group])),
        mean_frames=float(np.mean([r['vgn_calls'] for r in group])),
        mean_decisions=float(np.mean([r['view_decisions'] for r in group])),
        failures=dict(Counter(r['failure_reason'] for r in group if not primary_success(r))))
 (out/'summary.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2)+'\n')
 lines=['# GraspGen and task scoring in closed-loop simulation','',
  'Each trial starts under occlusion and includes camera motion, fusion, proposals, pregrasp planning, approach, closure and lift. The policy uses visible observations over time, without hidden meshes or true target poses. GraspGen shares a contact proxy, a fixed-pose 12-frame history, a 0.8 threshold, IK and motion cost. Executor settings vary by registration. VGN retains 0.9 and voxel history, so the comparison covers the entire backend.',
  '', 'VGN still runs in parallel each frame to retain the original TSDF/recording chain. GraspGen controls its own proposals and stopping. Timings include auxiliary inference in all arms. Physics stays enabled. The subsequent complete/feedback arms check the full approach and endpoint without inflating obstacles or imposing a new unknown-space gate. The nomap setting removes only the grasp planning map. Camera planning uses observed geometry. See experiment_plan.json for settings.',
  '', describe(metric) if metric is not None else 'Historical batch with a strict 3 mm all-contact criterion.',
  '', '| Method | Pickup | Part success in this batch | Legacy 3 mm success | Mean total time | Mean fused frames | Mean view decisions |', '|---|---:|---:|---:|---:|---:|---:|']
 for method,s in summary.items():lines.append(f"| {NAMES[method]} | {s['pickups']}/{s['trials']} | {s['primary_part_successes']}/{s['trials']} | {s['task_successes']}/{s['trials']} | {s['mean_task_seconds']:.2f} s | {s['mean_frames']:.1f} | {s['mean_decisions']:.1f} |")
 lines+=['','## Individual trials','','| Count | Object/Orientation | Part | Method | Pickup/Part | Time | Frames | Measured contacts and failure reason |','|---:|---|---|---|---|---:|---:|---|']
 for r in results:
    parts=' / '.join(', '.join(r['contact_audit']['finger_parts'][str(i)]) or 'No contact' for i in (9,10))
    lines.append(f"| {r['global_trial']} | {r['scene_id']} | {r['part_task_name']} | {NAMES[r['method']]} | {r['physical_success']}/{primary_success(r)} | {r['total_task_s']:.2f}s | {r['vgn_calls']} | {parts} (legacy 3 mm nearest-face rule) {r['failure_reason']} |")
 lines+=['','## Metrics and scope','',
  '- A pickup requires a lift over 2 cm, final bilateral contact and a hold of at least 30 physics frames at 60 Hz.',
  '- Part success follows evaluation_protocol.json. Older runs without a protocol use the 3 mm all-contact rule. task_success retains that result and primary_part_success uses this batch’s criterion. Full meshes and object poses are reserved for offline evaluation.',
  '- Frames count fusion/inference steps. A stable candidate can stop observation before the 80-frame cap.',
  '- Total time includes observation, both networks, candidate selection, view scoring/planning and execution. It excludes reset, model startup and/warm-up.',
  '- Fixed development scenes and repeats are diagnostic. The logs preserve initial states, unexpected contacts, scores, candidate histories and physics steps. Generalization remains untested.',
  '- Part boxes use visible points. Hidden regions remain unknown and cannot be treated as free space. New grasps require observed contact evidence on both sides.','']
 (out/'report.md').write_text('\n'.join(lines))


if __name__=='__main__':main()
