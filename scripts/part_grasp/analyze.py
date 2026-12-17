"""Offline actual-contact part success, separated from physical pickup."""
import argparse,hashlib,json,sys
from collections import Counter,defaultdict
from pathlib import Path
import numpy as np

REPO=Path(__file__).resolve().parents[2];ROOT=REPO
sys.path.insert(0,str(REPO/'scripts/contact_smoke'))
from analyze import audit_contacts


def main():
    p=argparse.ArgumentParser();p.add_argument('run',type=Path);a=p.parse_args()
    base=a.run.resolve();out=base/'analysis';out.mkdir(exist_ok=True)
    rows=json.loads((base/'trial_records.json').read_text())
    meta=json.loads((base/'state_recordings.json').read_text())
    results=[]
    for row,record in zip(rows,meta):
        physical=[json.loads(l) for l in (base/record['physics_file']).read_text().splitlines()]
        contact=audit_contacts(row,physical)
        success=bool(contact['tasks'][row['part_task']]['posthoc_compatible_success'] and row.get('legacy_direction_success',row['task_success']))
        trace=json.loads((base/f"part_trace_{row['global_trial']:02d}.json").read_text())
        item=dict(row)
        item.update(task_success=success,contact_audit=contact,
            source_state_file=str(base/record['state_file']),physics_file=str(base/record['physics_file']),
            total_task_s=sum(row['official'].get(k,0) for k in ('search_time','grasp_time')),
            semantic_first=trace[0],semantic_last=trace[-1],
            max_visible_allowed_pixels=max(t['visible_allowed_pixels'] for t in trace),
            first_stable_frame=next((t['frame'] for t in row['observation_trace'] if t.get('stable_candidates',0)>0),None),
            final_grasp_result=row['official']['result'],
            max_candidates=max(t['candidate_count'] for t in row['observation_trace']),
            max_stable_candidates=max(t.get('stable_candidates',0) for t in row['observation_trace']))
        item['state_sha256']=hashlib.sha256(Path(item['source_state_file']).read_bytes()).hexdigest()
        if success:reason='Pickup with both fingers on the requested part'
        elif row['physical_success']:reason='Pickup with off-target or unknown contact'
        elif not row['validation_trace']:reason='No stable part-compliant grasp'
        else:reason='Grasp started without a stable lift. Reason '+row['official']['result']
        item['failure_reason']=reason;results.append(item)
        print(row['global_trial'],row['part_task_name'],row['occlusion'],row['method'],
            'pickup',row['physical_success'],'part-task',success,contact['finger_parts'],flush=True)
    (out/'records.json').write_text(json.dumps(results,ensure_ascii=False,indent=2)+'\n')
    summary={}
    for method in sorted(set(r['method'] for r in results)):
        rs=[r for r in results if r['method']==method]
        summary[method]=dict(trials=len(rs),physical_successes=sum(r['physical_success'] for r in rs),
            task_successes=sum(r['task_success'] for r in rs),
            mean_total_time_s=float(np.mean([r['total_task_s'] for r in rs])),
            mean_frames=float(np.mean([r['vgn_calls'] for r in rs])))
    (out/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
    lines=['# Part-specific active grasping · Closed-loop diagnostics','',
        'Approach direction is unrestricted by default. All methods share visible labels, fusion, part filtering, grasp generation and execution. Only view scoring differs. Here task_success uses measured contact after execution. Older runtime logs only tested direction.','',
        'The simulator labels visible target surfaces in each RGB-D frame. The planner retains past observations and uses robot camera poses without access to the complete model, hidden labels or true object pose.','',
        '| Method | Stable pickups | Task successes | Mean search and execution time | Mean fused frames |','|---|---:|---:|---:|---:|']
    names={'part_geometry':'Part filtering + geometry NBV','part_nbv':'Part filtering + region score NBV'}
    for method,s in summary.items():lines.append(f"| {names[method]} | {s['physical_successes']}/{s['trials']} | {s['task_successes']}/{s['trials']} | {s['mean_total_time_s']:.1f} s | {s['mean_frames']:.1f} |")
    lines+=['','## Individual trials','','| ID | Scenes | Instruction | Method | Stable pickups / Part success | Frames | Time | Initially visible part pixels | Outcome |','|---:|---|---|---|---|---:|---:|---:|---|']
    for r in results:
        lines.append(f"| {r['global_trial']} | {r['scene_id']} | {r['part_task_name']} | {names[r['method']]} | {r['physical_success']} / {r['task_success']} | {r['vgn_calls']} | {r['total_task_s']:.1f}s | {r['semantic_first']['visible_allowed_pixels']} | {r['failure_reason']} |")
    lines+=['','## Evaluation and limits','',
        '- A lift must exceed 2 cm with both fingers in contact at termination and a hold of at least 0.5 s. All significant finger contacts in the last 0.5 s must lie in the allowed union.',
        '- Contacts over 3 mm from the visual mesh remain unresolved. VHACD collision geometry approximates the visual surface.',
        '- Predicted contacts based on the VGN pose and width approximate actual finger contact.',
        '- self denotes self-occlusion only. External scenes add fixed screens. Check visibility.json for measured visibility in the first frame.',
        '- 80 frames is the maximum. A stable permitted grasp may execute earlier. Multiple frames can share a viewpoint.',
        '- No extra grasp collision threshold applies. Physics stays active. Table/screen contacts remain in the audit.',
        '- These fixed development scenes cannot establish a general advantage for region-weighted NBV over geometry.','']
    (out/'report.md').write_text('\n'.join(lines))


if __name__=='__main__':main()
