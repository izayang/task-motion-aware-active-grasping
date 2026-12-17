"""All-attempt, same-condition analysis of workspace-information ablations."""
import argparse
from collections import Counter
import json
from pathlib import Path
import subprocess
import sys
import numpy as np
from analyze_path_information import stats,mean

ROOT=Path(__file__).resolve().parents[3]
METHODS=['depth_task','prior_geometry','prior_task']
LABELS={'depth_task':'Development baseline with depth evidence and task scoring',
        'prior_geometry':'Shared prior + geometry','prior_task':'Shared prior + task score'}


def main():
    p=argparse.ArgumentParser();p.add_argument('run',type=Path);a=p.parse_args();run=a.run.resolve()
    subprocess.run([sys.executable,str(ROOT/'runtime/feedback/analyze.py'),str(run)],check=True,stdout=subprocess.DEVNULL)
    dest=run/'analysis';rows=json.loads((dest/'records.json').read_text())
    for r in rows:
        audit=r['phase_contact_audit']
        sensing=audit['observation_finger_target_contact_steps'] or any(v for k,v in audit['contacts_by_phase'].items()
            if k in ('observation','view_planning','observation_motion'))
        r['strict_clean']=bool(r['clean_task_success'] and not sensing)
        r['observation_contact']=bool(sensing);r['unexpected_contact']=bool(sensing or any(r['contacts'].values()))
        r['extra_scoring_s']=0.;r['path_choice_changes']=0
        r['view_planning_s']=sum(x['planning_s'] for d in r['path_decisions'] for x in d['paths'])
        last=r['validation_trace'][-1] if r['validation_trace'] else None
        r['failure_stage']='none' if r['task_success'] else ('wrong_direction' if r['physical_success'] else
            ('execution' if r['official'].get('grasp_time') else (last['result'] if last else r['stop_reason'])))
        evidence=[x['corridor'] for v in r['validation_trace'] for c in v['candidates'] for x in c['attempts'] if 'corridor'in x]
        r['knowledge_audit']=dict(queries=len(evidence),
            prior_only_samples_used=sum(x['prior_only_samples_used'] for x in evidence),
            full_paths_that_need_prior_to_pass=sum(x['observed_free_fraction']<.9<=x['free_fraction'] for x in evidence),
            prior_contradicted=any(d['map']['workspace_knowledge']['contradicted'] for d in r['path_decisions']) or
                any(v['map']['workspace_knowledge']['contradicted'] for v in r['validation_trace']),
            first_validation=r['validation_trace'][0]['result'] if r['validation_trace'] else None,
            first_stable_frame=next((o['frame'] for o in r['observation_trace'] if o['stable']),None))
        assert r['vgn_calls']==len(r['observation_trace'])==len(r['pool_trace'])
        for d in r['path_decisions']:
            if d['chosen'] is not None:assert d['paths'][d['chosen']]['feasible']
    summary={}
    for m in METHODS:
        rs=[r for r in rows if r['method']==m];s=stats(rs)
        s.update(mean_search_s=mean([r['official']['search_time'] for r in rs]),
            first_validation_ready=sum(r['knowledge_audit']['first_validation']=='ready' for r in rs),
            unknown_feedback_events=sum(v['result']=='observe_unknown_corridor' for r in rs for v in r['validation_trace']),
            prior_contradiction_trials=sum(r['knowledge_audit']['prior_contradicted'] for r in rs),
            trials_with_prior_enabled_acceptance=sum(r['knowledge_audit']['full_paths_that_need_prior_to_pass']>0 for r in rs))
        summary[m]=s
    strata={key:{value:{m:stats([r for r in rows if r['method']==m and r[key]==value]) for m in METHODS}
        for value in sorted({r[key] for r in rows})} for key in ('task','band','family')}
    pairs=[];paired={}
    key=lambda r:(r['scene_id'],r['task'],r['repeat'])
    for first,second in [('depth_task','prior_task'),('prior_geometry','prior_task')]:
        left={key(r):r for r in rows if r['method']==first}
        right={key(r):r for r in rows if r['method']==second};assert left.keys()==right.keys()
        group=[]
        for k,x in left.items():
            y=right[k]
            group.append(dict(methods=[first,second],scene=k[0],task=k[1],repeat=k[2],trials=[x['global_trial'],y['global_trial']],
                strict_clean=[x['strict_clean'],y['strict_clean']],task_success=[x['task_success'],y['task_success']],
                total_s=[x['total_task_s'],y['total_task_s']],frames=[x['vgn_calls'],y['vgn_calls']],
                delta_s=y['total_task_s']-x['total_task_s']))
        both=[r for r in group if all(r['strict_clean'])]
        paired[first+'_vs_'+second]=dict(n=len(group),both_clean=len(both),
            first_only_clean=sum(r['strict_clean']==[True,False] for r in group),
            second_only_clean=sum(r['strict_clean']==[False,True] for r in group),
            neither_clean=sum(not any(r['strict_clean']) for r in group),
            jointly_clean_mean_delta_s=mean([r['delta_s'] for r in both]),
            jointly_clean_median_delta_s=float(np.median([r['delta_s'] for r in both])) if both else None,
            jointly_clean_mean_frames_delta=mean([r['frames'][1]-r['frames'][0] for r in both]))
        pairs.extend(group)
    for name,value in [('records',rows),('knowledge_summary',summary),('knowledge_strata',strata),('knowledge_pairs',pairs),('knowledge_paired_summary',paired)]:
        (dest/(name+'.json')).write_text(json.dumps(value,ensure_ascii=False,indent=2)+'\n')
    lines=['# Workspace knowledge experiment','',
        'All attempts count. Strict success requires completing the task without any audited unexpected contact. Time covers search and execution, excluding reset.',
        'The first contrast includes the workspace prior. The second holds the prior, task filter and executor fixed to isolate task scoring.','',
        '| Method | Count | Task success | Strict success | Mean total time s | Mean search s | Mean frames | First check passed | Corridor revisits |',
        '|---|---:|---:|---:|---:|---:|---:|---:|---:|']
    for m,s in summary.items():lines.append(f"| {LABELS[m]} | {s['n']} | {s['task']} | {s['strict_clean']} | {s['mean_total_s']:.2f} | {s['mean_search_s']:.2f} | {s['mean_frames']:.2f} | {s['first_validation_ready']} | {s['unknown_feedback_events']} |")
    lines+=['','Times include failures. For tasks where both methods achieved strict success, the paired statistics are','','```json',json.dumps(paired,ensure_ascii=False,indent=2),'```','',
        '| Strict success within budget | Baseline | Prior + geometry | Prior + task |','|---|---:|---:|---:|']
    for t in ('20','30','45','60','90','180'):lines.append('| '+t+' s | '+' | '.join(str(summary[m]['strict_success_by_s'][t]) for m in METHODS)+' |')
    lines+=['','## Breakdown','','| Condition | Method | Count | Task success | Strict success | Mean frames |','|---|---|---:|---:|---:|---:|']
    for dim in ('task','band'):
        for v,groups in strata[dim].items():
            for m,s in groups.items():lines.append(f"| {dim}={v} | {LABELS[m]} | {s['n']} | {s['task']} | {s['strict_clean']} | {s['mean_frames']:.2f} |")
    lines+=['','## Per trial','','| ID | Method | Scenes/Task | Task/Strict success | Total time s | Frames | Reason |','|---:|---|---|---|---:|---:|---|']
    for r in rows:lines.append(f"| {r['global_trial']} | {LABELS[r['method']]} | {r['scene_id']}/{r['task']} | {r['task_success']}/{r['strict_clean']} | {r['total_task_s']:.2f} | {r['vgn_calls']} | {r['failure_stage']} |")
    lines+=['','## All unexpected contacts','','| ID | Method | Observation | Steps with support contact | Steps with non-target contact | Steps with non-finger target contact |','|---:|---|---|---:|---:|---:|']
    for r in rows:
        if r['unexpected_contact']:lines.append(f"| {r['global_trial']} | {LABELS[r['method']]} | {r['observation_contact']} | {r['contacts']['robot_support_contact_steps']} | {r['contacts']['robot_other_object_contact_steps']} | {r['contacts']['nonfinger_target_contact_steps']} |")
    lines+=['','## Interpretation','',
        'Each known development condition ran once. Within each condition, methods ran consecutively in random order. OMPL and sensing are asynchronous. These data cannot establish significance or generalization.',
        'The 90% sample threshold and full motion checks remain. They give no guarantee over all unknown space.',
        'The overhead free-space prior must hold. Complete physics traces are audited offline. The online planner never receives complete geometry.','']
    (dest/'knowledge_report.md').write_text('\n'.join(lines)+'\n')
    print(json.dumps(dict(summary=summary,paired=paired),ensure_ascii=False,indent=2))


if __name__=='__main__':main()
