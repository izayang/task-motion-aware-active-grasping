"""Paired outcomes and timing, without treating early failures as speed wins."""
import argparse,json,itertools
from pathlib import Path
from collections import Counter
import numpy as np
from analyze_graspgen import NAMES
from contact_success import primary_success, describe


def main():
    parser=argparse.ArgumentParser();parser.add_argument('run',type=Path);a=parser.parse_args()
    base=a.run.resolve();out=base/'analysis';rows=json.loads((out/'records.json').read_text())
    methods=list(dict.fromkeys(r['method'] for r in rows));statistics={};pairs=[]
    key=lambda r:(r['scene_id'],r['part_task'],r.get('repeat',1))
    avg=lambda xs:float(np.mean(xs)) if xs else None
    for m in methods:
        group=[r for r in rows if r['method']==m];ok=[r for r in group if primary_success(r)]
        statistics[m]=dict(n=len(group),successes=len(ok),pickups=sum(r['physical_success'] for r in group),
            mean_all_s=avg([r['total_task_s'] for r in group]),
            mean_success_s=avg([r['total_task_s'] for r in ok]),
            mean_success_frames=avg([r['vgn_calls'] for r in ok]),
            mean_frames=avg([r['vgn_calls'] for r in group]),
            non_target_contact_trials=sum(r['audit']['robot_other_object_contact_steps']>0 for r in group),
            support_contact_trials=sum(r['audit']['robot_support_contact_steps']>0 for r in group),
            candidate_attempts=sum(len(r['executor'].get('candidate_attempts',[])) for r in group),
            by_task={task:dict(n=len(rs:=[r for r in group if (r['object_name']+'/'+r['part_task_name'])==task]),
                              successes=sum(primary_success(r) for r in rs),
                              pickups=sum(r['physical_success'] for r in rs))
                     for task in dict.fromkeys(r['object_name']+'/'+r['part_task_name'] for r in group)})
    for left,right in itertools.combinations(methods,2):
        x={key(r):r for r in rows if r['method']==left};y={key(r):r for r in rows if r['method']==right}
        common=sorted(x.keys()&y.keys());both=[k for k in common if primary_success(x[k]) and primary_success(y[k])]
        # All methods must reset to the same actual joint and object states.
        qdiff=[];odiff=[]
        for k in common:
            qdiff.append(np.max(abs(np.asarray(x[k]['audit']['initial_q'])-y[k]['audit']['initial_q'])))
            for ox,oy in zip(x[k]['audit']['initial_objects'],y[k]['audit']['initial_objects']):
                odiff.append(np.max(abs(np.r_[ox['pose'][0],ox['pose'][1]]-np.r_[oy['pose'][0],oy['pose'][1]])))
        pairs.append(dict(left=left,right=right,matched=len(common),both_success=len(both),
            left_only=sum(primary_success(x[k]) and not primary_success(y[k]) for k in common),
            right_only=sum(primary_success(y[k]) and not primary_success(x[k]) for k in common),
            mean_right_minus_left_on_joint_success_s=avg([y[k]['total_task_s']-x[k]['total_task_s'] for k in both]),
            maximum_initial_joint_difference=max(qdiff,default=None),
            maximum_initial_object_pose_component_difference=max(odiff,default=None)))
    (out/'paired_statistics.json').write_text(json.dumps(dict(methods=statistics,pairs=pairs),ensure_ascii=False,indent=2)+'\n')
    fmt=lambda x:'—' if x is None else f'{x:.2f}'
    metric_path=base/'evaluation_protocol.json'
    metric_text=describe(json.loads(metric_path.read_text())) if metric_path.exists() else 'Legacy batch under the 3 mm all-contact rule.'
    lines=['# Paired statistics and failure audit','',metric_text,'',
        'Early failures can lower the overall mean. Conditional times describe successful trials only. Shared-success times appear separately.','',
        '| Method | Successful part tasks | Pickup | Mean seconds over attempts | Mean seconds on success | Mean fused frames |',
        '|---|---:|---:|---:|---:|---:|']
    for m,s in statistics.items():lines.append(f"| {NAMES[m]} | {s['successes']}/{s['n']} | {s['pickups']}/{s['n']} | {fmt(s['mean_all_s'])} | {fmt(s['mean_success_s'])} | {fmt(s['mean_frames'])} |")
    lines+=['','## By task','','| Method | Task | Part success in this batch | Pickup |','|---|---|---:|---:|']
    for m,s in statistics.items():
        for t,n in s['by_task'].items():lines.append(f"| {NAMES[m]} | {t} | {n['successes']}/{n['n']} | {n['pickups']}/{n['n']} |")
    lines+=['','## Paired success and time','','A negative right-minus-left value favors the right policy. Few matching successes limit the speed comparison.',
        '', '| Left | Right | Pairs | Left only | Right only | Both succeeded | Right minus left on shared successes (s) |',
        '|---|---|---:|---:|---:|---:|---:|']
    for s in pairs:lines.append(f"| {NAMES[s['left']]} | {NAMES[s['right']]} | {s['matched']} | {s['left_only']} | {s['right_only']} | {s['both_success']} | {fmt(s['mean_right_minus_left_on_joint_success_s'])} |")
    lines+=['','## Contact logs','','Grasp planning used relaxed settings. Counts represent trials with contact, with phase and duration recorded separately. No improvement in collision avoidance is claimed.',
        '', '| Method | Trials with non-target contact | Trials with table contact |','|---|---:|---:|']
    for m,s in statistics.items():lines.append(f"| {NAMES[m]} | {s['non_target_contact_trials']}/{s['n']} | {s['support_contact_trials']}/{s['n']} |")
    lines+=['','## Scope','',
        '- Trials match on object orientation and repetition. See paired_statistics.json for measured initial joint and object pose differences.',
        '- Frames are fused throughout camera motion. See report.md for the number of view decisions.',
        '- Preannotated meshes render visible labels. Hidden geometry is available for post-execution audits only.',
        '- Upstream ActiveGrasp remains unchanged. These VGN/GraspGen rows compare development variants for part-conditioned grasping.',
        '- The two objects and two orientations form a development set. Generalization requires new objects and layouts.','']
    (out/'paired_report.md').write_text('\n'.join(lines))
    print(json.dumps(statistics,ensure_ascii=False,indent=2))


if __name__=='__main__':main()
