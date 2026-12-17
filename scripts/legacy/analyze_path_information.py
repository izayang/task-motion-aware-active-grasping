"""Audit paired endpoint/path experiments, keeping failures and scoring overhead."""
import argparse
from collections import Counter
import json
from pathlib import Path
import subprocess
import sys
import numpy as np

ROOT=Path(__file__).resolve().parents[3]
METHODS=['endpoint_motion','path_motion']
LABELS=['Endpoint baseline','Path information']


def mean(values):
    return float(np.mean(values)) if values else None


def stats(rows):
    return dict(n=len(rows),physical=sum(r['physical_success'] for r in rows),
        task=sum(r['task_success'] for r in rows),strict_clean=sum(r['strict_clean'] for r in rows),
        mean_total_s=mean([r['total_task_s'] for r in rows]),
        mean_success_s=mean([r['total_task_s'] for r in rows if r['strict_clean']]),
        mean_frames=mean([r['vgn_calls'] for r in rows]),
        mean_decisions=mean([len(r['path_decisions']) for r in rows]),
        mean_validation_s=mean([r['validation_wall_s'] for r in rows]),
        mean_view_planning_s=mean([r['view_planning_s'] for r in rows]),
        mean_extra_scoring_s=mean([r['extra_scoring_s'] for r in rows]),
        mean_observation_execution_s=mean([sum(d.get('execution',{}).get('wall_s',0.)
            for d in r['path_decisions']) for r in rows]),
        choice_changes=sum(r['path_choice_changes'] for r in rows),
        decisions=sum(len(r['path_decisions']) for r in rows),
        strict_success_by_s={str(t):sum(r['strict_clean'] and r['total_task_s']<=t for r in rows)
                             for t in (20,30,45,60,90,180)},
        failure_reasons=dict(Counter(r['failure_stage'] for r in rows if not r['task_success'])),
        observation_contact_trials=sum(r['observation_contact'] for r in rows),
        any_unexpected_contact_trials=sum(r['unexpected_contact'] for r in rows))


def main():
    parser=argparse.ArgumentParser();parser.add_argument('run',type=Path)
    out=parser.parse_args().run.resolve()
    subprocess.run([sys.executable,str(ROOT/'runtime/feedback/analyze.py'),str(out)],
                   check=True,stdout=subprocess.DEVNULL)
    dest=out/'analysis';rows=json.loads((dest/'records.json').read_text())
    for r in rows:
        audit=r['phase_contact_audit']
        sensing=audit['observation_finger_target_contact_steps'] or any(v for k,v in audit['contacts_by_phase'].items()
            if k in ('observation','view_planning','observation_motion'))
        r['strict_clean']=bool(r['clean_task_success'] and not sensing)
        r['observation_contact']=bool(sensing)
        r['unexpected_contact']=bool(sensing or any(r['contacts'].values()))
        r['extra_scoring_s']=sum(d['path_information'].get('additional_scoring_s',0.) for d in r['path_decisions'])
        r['path_choice_changes']=sum(d['path_information'].get('choice_changed',False) for d in r['path_decisions'])
        r['view_planning_s']=sum(p['planning_s'] for d in r['path_decisions'] for p in d['paths'])
        last=r['validation_trace'][-1] if r['validation_trace'] else None
        r['failure_stage']='none' if r['task_success'] else ('wrong_direction' if r['physical_success'] else
            ('execution' if r['official'].get('grasp_time') else (last['result'] if last else r['stop_reason'])))
        for d in r['path_decisions']:
            info=d['path_information'];chosen=d['chosen']
            if chosen is not None:
                assert d['paths'][chosen]['feasible'] and d['paths'][chosen].get('checked',True)
            if info['mode']=='path':assert chosen==info['path_choice']
        assert r['vgn_calls']==len(r['observation_trace'])==len(r['pool_trace'])
    summary={m:stats([r for r in rows if r['method']==m]) for m in METHODS}
    strata={dim:{v:{m:stats([r for r in rows if r[dim]==v and r['method']==m]) for m in METHODS}
                 for v in sorted({r[dim] for r in rows})} for dim in ('task','band','family')}
    key=lambda r:(r['scene_id'],r['task'],r['repeat'])
    left={key(r):r for r in rows if r['method']==METHODS[0]}
    right={key(r):r for r in rows if r['method']==METHODS[1]}
    assert left.keys()==right.keys()
    pairs=[]
    for k,a in left.items():
        b=right[k]
        pairs.append(dict(scene=k[0],task=k[1],repeat=k[2],trials=[a['global_trial'],b['global_trial']],
            strict_clean=[a['strict_clean'],b['strict_clean']],task_success=[a['task_success'],b['task_success']],
            total_s=[a['total_task_s'],b['total_task_s']],frames=[a['vgn_calls'],b['vgn_calls']],
            decisions=[len(a['path_decisions']),len(b['path_decisions'])],
            delta_s=b['total_task_s']-a['total_task_s'],path_choice_changes=b['path_choice_changes'],
            additional_scoring_s=b['extra_scoring_s']))
    both=[p for p in pairs if all(p['strict_clean'])]
    paired=dict(n=len(pairs),both_clean=len(both),
        only_endpoint_clean=sum(p['strict_clean']==[True,False] for p in pairs),
        only_path_clean=sum(p['strict_clean']==[False,True] for p in pairs),
        both_failed_clean=sum(not any(p['strict_clean']) for p in pairs),
        jointly_clean_mean_delta_s=mean([p['delta_s'] for p in both]),
        jointly_clean_median_delta_s=float(np.median([p['delta_s'] for p in both])) if both else None,
        jointly_clean_mean_frames_delta=mean([p['frames'][1]-p['frames'][0] for p in both]))
    for name,data in [('records',rows),('path_summary',summary),('path_strata',strata),('path_pairs',pairs),('path_paired_summary',paired)]:
        (dest/(name+'.json')).write_text(json.dumps(data,ensure_ascii=False,indent=2)+'\n')
    plan=json.loads((out/'experiment_plan.json').read_text())
    smoke=plan['split']=='smoke'
    lines=['# Path information score'+('Interface check only' if smoke else 'Full paired experiment'),'',
        'Metrics come from every trial and the physics logs. Time difference equals path − endpoint, with negative values favoring path scoring.',
        'Both arms are development systems. Neither represents the complete upstream method. Direct attribution against unconstrained grasping would be invalid.','',
        '## Comparison','',
        f"Total {len(rows)} trials, {len(pairs)} scene, task and repeat pairs. Both arms share VGN, maps, task constraints, camera candidates, planner, full motion checks, stopping and a motion weight of 0.25. Only endpoint versus path scoring varies.",
        'Total time includes search, grasp and extra scoring, excluding reset. RGB-D fusion and VGN run during observation. The 80-frame limit is a ceiling.',
        'Strict success requires task completion without arm contact with the support/non-target objects, non-finger target contact or premature finger contact during observation. Direction is evaluated at bilateral contact.','',
        '## Overall results','',
        '| Method | Count | Pickup | Task success | Strict success | Mean time over all attempts s | Mean time on strict successes s | Mean frames | Mean decisions |',
        '|---|---:|---:|---:|---:|---:|---:|---:|---:|']
    for m,label in zip(METHODS,LABELS):
        s=summary[m];success='—' if s['mean_success_s'] is None else f"{s['mean_success_s']:.2f}"
        lines.append(f"| {label} | {s['n']} | {s['physical']} | {s['task']} | {s['strict_clean']} | {s['mean_total_s']:.2f} | {success} | {s['mean_frames']:.2f} | {s['mean_decisions']:.2f} |")
    lines+=['','Fast failures can lower the overall mean. We report matched times for shared successes to account for different success sets.','',
        '```json',json.dumps(paired,ensure_ascii=False,indent=2),'```','',
        '| Strict success by time limit | Endpoint | Path information |','|---|---:|---:|']
    for t in ('20','30','45','60','90','180'):
        lines.append(f"| {t} s | {summary[METHODS[0]]['strict_success_by_s'][t]} | {summary[METHODS[1]]['strict_success_by_s'][t]} |")
    lines+=['','## Time breakdown','',
        '| Seconds per attempt | Endpoint | Path information |','|---|---:|---:|']
    for label,k in [('Camera planning','mean_view_planning_s'),('Extra path scoring','mean_extra_scoring_s'),
                    ('Camera motion and concurrent perception','mean_observation_execution_s'),('Full grasp verification','mean_validation_s')]:
        lines.append(f"| {label} | {summary[METHODS[0]][k]:.3f} | {summary[METHODS[1]][k]:.3f} |")
    s=summary[METHODS[1]]
    lines+=['',f"Path scoring considered {s['decisions']} decisions and changed {s['choice_changes']} choices. Endpoint scores were recomputed for the same maps and paths. The count shows changes in ranking without identifying their effect on success.",'',
        '## By task and occlusion','',
        '| Condition | Method | Count | Strict success | Mean time over all attempts s |','|---|---|---:|---:|---:|']
    for dim in ('task','band'):
        for value,data in strata[dim].items():
            for m,label in zip(METHODS,LABELS):
                s=data[m];lines.append(f"| {dim}={value} | {label} | {s['n']} | {s['strict_clean']} | {s['mean_total_s']:.2f} |")
    lines+=['','## Paired outcomes','',
        '| Trial IDs, endpoint/path | Scenes | Task | Strict success | Total time s | Frames | Changed choices |',
        '|---|---|---|---|---|---|---:|']
    for p in pairs:
        lines.append(f"| {p['trials']} | {p['scene']} | {p['task']} | {p['strict_clean']} | {[round(t,2) for t in p['total_s']]} | {p['frames']} | {p['path_choice_changes']} |")
    lines+=['','## Failures and contacts','',
        '| ID | Method | Scenes/Task | Stop reason | Last failed stage | Unexpected contact |',
        '|---:|---|---|---|---|---|']
    for r in rows:
        if not r['strict_clean']:
            lines.append(f"| {r['global_trial']} | {r['method']} | {r['scene_id']}/{r['task']} | {r['stop_reason']} | {r['failure_stage']} | {r['unexpected_contact']} |")
    lines+=['','## Scope','',
        'This pilot uses one layout per original object across four objects, with correlated task and occlusion variants. Planning and sensing vary. The sample does not establish significance or generalization. Videos illustrate selected runs. Aggregate findings include all trials.',
        'Camera stopping rules are unchanged. Early termination can reduce realized gain. More predicted information need not resolve grasp uncertainty.',
        'Original configuration in `experiment_plan.json`, Source revision/Hashes in `protocol.json`, Data in `trial_records.json`, `physics_trial_*.jsonl`, `observations_*.npz`.No separate source copy was saved.']
    (dest/'path_report.md').write_text('\n'.join(lines)+'\n')
    print(json.dumps(dict(summary=summary,paired=paired),ensure_ascii=False,indent=2))


if __name__=='__main__':main()
