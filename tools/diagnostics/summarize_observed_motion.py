"""Summarize the registered stationary-scene experiment without merging arms."""
import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path
import statistics
import numpy as np

NAMES={'restored':'Recovery + known table','hand_sweep':'Add gripper approach cost',
       'full_motion':'Add full-arm path cost'}


def main():
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('batch',type=Path)
    args=ap.parse_args();b=args.batch.resolve()
    rows=json.loads((b/'analysis/records.json').read_text())
    plan=json.loads((b/'experiment_plan.json').read_text())
    assert len(rows)==len(plan['trials'])
    groups={a:[r for r in rows if r['ablation_arm']==a] for a in NAMES}
    stage={r['global_trial']:r for r in json.loads((b/'analysis/execution_stage_audit.json').read_text())}
    motion={r['global_trial']:r for r in json.loads((b/'analysis/target_motion_audit.json').read_text())}
    stats={}
    for arm,rs in groups.items():
        ts=[r['total_task_s'] for r in rs]
        path_events=[e for r in rs for e in r['validation_trace'] if e.get('selection')=='observed_motion_soft_cost']
        stats[arm]=dict(n=len(rs),pickups=sum(r['physical_success'] for r in rs),
            part_successes=sum(r['primary_part_success'] for r in rs),mean_s=statistics.mean(ts),
            median_s=statistics.median(ts),p90_s=float(np.percentile(ts,90)),
            mean_search_s=statistics.mean(r['official']['search_time'] for r in rs),
            mean_grasp_s=statistics.mean(r['official'].get('grasp_time',0) for r in rs),
            mean_frames=statistics.mean(r['vgn_calls'] for r in rs),
            success_by_deadline={str(t):sum(r['primary_part_success'] and r['total_task_s']<=t for r in rs) for t in (20,30,45)},
            official_results=dict(Counter(r['official']['result'] for r in rs)),
            changed_first_ready=sum(e.get('changed_first_ready',False) for e in path_events),
            motion_checks=sum(len(e['candidates']) for e in path_events),
            motion_check_time_s=sum(c.get('observed_motion',{}).get('wall_s',0) for e in path_events for c in e['candidates']),
            preclosure_motion_review=sum(motion[r['global_trial']]['status']=='review_required' for r in rs))
    key=lambda r:(r['scene_id'],r['part_task'],r['repeat'])
    reference={key(r):r for r in groups['restored']};pairs={}
    for arm in ('hand_sweep','full_motion'):
        g={key(r):r for r in groups[arm]};assert reference.keys()==g.keys()
        both=[k for k in reference if reference[k]['primary_part_success'] and g[k]['primary_part_success']]
        qdiff=[];pdiff=[]
        for k in reference:
            a,c=reference[k],g[k]
            for field in ('object_id','allowed_parts','backend_seed','stability_window','motion_objective',
                          'support_cost_weight','finger_contact_guard','known_table_prior','author_grasp_map'):
                assert a[field]==c[field],(k,field)
            qdiff.append(float(np.max(np.abs(np.array(a['audit']['initial_q'])-c['audit']['initial_q']))))
            for x,y in zip(a['audit']['initial_objects'],c['audit']['initial_objects']):
                pdiff.append(float(np.linalg.norm(np.array(x['pose'][0])-y['pose'][0])))
        pairs[arm]=dict(both_success=len(both),
            gained=[list(k) for k in reference if not reference[k]['primary_part_success'] and g[k]['primary_part_success']],
            lost=[list(k) for k in reference if reference[k]['primary_part_success'] and not g[k]['primary_part_success']],
            both_success_mean_time_change_s=statistics.mean(g[k]['total_task_s']-reference[k]['total_task_s'] for k in both) if both else None,
            max_initial_joint_component_difference_rad=max(qdiff),max_initial_object_translation_difference_m=max(pdiff))
    initialization=[json.loads(l) for l in (b/'scene_initialization.jsonl').read_text().splitlines()]
    assert len(initialization)==len(rows) and all(x['status']=='stationary' for x in initialization)
    result=dict(methods=stats,pairs=pairs,initialization=dict(n=len(initialization),
        maximum_setup_sim_s=max(x['simulated_s'] for x in initialization),
        maximum_final_linear_m_s=max(x['final_max_linear_m_s'] for x in initialization),
        maximum_final_angular_rad_s=max(x['final_max_angular_rad_s'] for x in initialization)),
        protocol_sha256=hashlib.sha256((b/'protocol.json').read_bytes()).hexdigest())
    (b/'analysis/controlled_summary.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    lines=['# Approach and closure failures in paired stationary scenes','',
        'All arms extend the speedup development revision with a shared table plane and settled starts. Recovery differs from upstream ActiveGrasp.',
        '', '## Shared controls','',
        '5 object classes and 11 part tasks, each with two occluded layouts. Three arms rotated through 22 conditions for 66 attempts with one seed per condition. This is a development test.',
        'All arms share GraspGen, observed labels and history, task NBV, motion weight 0.25, 12-frame stability, quality 0.8, up to four actions, planner and speed.',
        'Objects settle passively until linear speed <1 mm/s, angular speed <0.01 rad/s hold for 1 s. Only then do bounding-box estimation, observation and timing begin. The arm tracks the reset pose. Friction and object dynamics are unchanged.',
        'Each arm receives the known table, target box and visible part labels. Obstacle costs use fused depth and robot geometry only.',
        '', '## Changes','',
        '- Approach scoring counts observed points inside the open gripper or swept solids in the last 6 cm. The finger gap stays free. Counts determine the 0–1 soft cost at weight 0.2 without robot inflation or penalties for unknown space.',
        '- The full-arm score samples links along planned transfer and approach paths. Measured interference has weight 0.3. Up to four stable candidates are compared with an early exit for low interference. The score alone cannot reject every action.',
        '- All arms retain physical contact. Recovery uses an empty grasp planning map and a measured observation map. Scores give no continuous collision guarantee.',
        '', '## Outcome','',
        '| Method | Stable pickup | Requested part success | Mean over all attempts | Median | P90 | Mean fused frames |',
        '|---|---:|---:|---:|---:|---:|---:|']
    for a,s in stats.items():
        lines.append(f"| {NAMES[a]} | {s['pickups']}/{s['n']} | {s['part_successes']}/{s['n']} | {s['mean_s']:.2f}s | {s['median_s']:.2f}s | {s['p90_s']:.2f}s | {s['mean_frames']:.1f} |")
    lines+=['','Wall time includes sensing, inference, scoring, planning and execution, excluding reset and warm-up. Frames can share a viewpoint. Pickup requires a lift over 2 cm and final bilateral contact held for 0.5 s. See the frozen evaluation_protocol.json for part criteria.',
        '', '## Trials and physical evidence','',
        'Displacement is the maximum from grasp onset until the close command. Neither shift nor contact alone implies failure. See execution_stage_audit.json for motion during closure and lift.',
        '', '| ID | Condition/Part | Setting | Pickup/Part | Total time | Execution result | Target displacement before closure |',
        '|---:|---|---|---|---:|---|---:|']
    for r in rows:
        n=r['global_trial'];m=motion[n]['grasp_approach_maximum']
        lines.append(f"| {n} | {r['scene_id']} / {r['part_task']} | {NAMES[r['ablation_arm']]} | {r['physical_success']}/{r['primary_part_success']} | {r['total_task_s']:.2f}s | {r['official']['result']} | {m['translation_m']*1000:.1f} mm / {m['rotation_deg']:.1f}° |")
    lines+=['','## Original record','',
        '- experiment_plan.json, protocol.json, registered_source.zip · Registration and source snapshot.',
        '- scene_initialization.jsonl · Settling checks with setup time recorded separately.',
        '- trial_records.json, backend_trace_*.json, physics_trial_*.jsonl · Candidates, execution, 60 Hz contacts and object motion.',
        '- analysis/records.json · Offline part audit. See controlled_summary.json for grouped and paired results.',
        '- analysis/execution_stage_audit.json · Contacts and displacement by command time. See target_motion_audit.json for preclosure shifts.','']
    (b/'analysis/controlled_report.md').write_text('\n'.join(lines))
    print(json.dumps(result,ensure_ascii=False,indent=2))


if __name__=='__main__':main()
