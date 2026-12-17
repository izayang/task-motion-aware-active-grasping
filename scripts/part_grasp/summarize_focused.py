"""Frozen-metric, paired outcome/time report for the four efficiency arms."""
import argparse,hashlib,itertools,json
from collections import defaultdict
from pathlib import Path
import numpy as np
from contact_success import ContactSuccessEvaluator, describe

REPO=Path(__file__).resolve().parents[2]
NAMES={
    'gg_contact_support_best_nomap':'Baseline',
    'gg_contact_support_best_fast_nomap':'Faster computation only',
    'gg_focus_support_best_fast_nomap':'Faster computation + focused',
    'gg_path_support_best_fast_nomap':'Focused + path information'}


def mean(values):
    return float(np.mean(values)) if len(values) else None


def main():
    from audit_contact_tolerance import evaluate
    ap=argparse.ArgumentParser();ap.add_argument('run',type=Path);a=ap.parse_args();base=a.run.resolve()
    out=base/'analysis';rows=json.loads((out/'records.json').read_text())
    plan=json.loads((base/'experiment_plan.json').read_text())
    protocol=json.loads((base/'protocol.json').read_text())
    assert len(rows)==plan['planned_trials'], 'Do not report incomplete batch as final'
    metric=json.loads((base/'evaluation_protocol.json').read_text())
    assert hashlib.sha256((base/'evaluation_protocol.json').read_bytes()).hexdigest()==protocol['evaluation_protocol_sha256']
    # Registered source/config files must not have been edited during this batch.
    checked={}
    for name,digest in protocol['source_sha256'].items():
        path=REPO/name
        checked[name]=hashlib.sha256(path.read_bytes()).hexdigest()==digest
    assert all(checked.values()),[k for k,v in checked.items() if not v]
    shared_keys=['scene_id','config','object_id','part_task','allowed_parts','task',
        'backend','backend_seed','target_index','view_library','recovery','lazy_views',
        'event_recovery','stability_window','motion_objective','collision_profile',
        'grasp_execution_profile','author_candidate_limit','author_complete_approach',
        'author_planning_feedback','finger_contact_guard','support_cost_weight',
        'support_best_stable','author_grasp_map']
    conditions={}
    for row in rows:
        key=(row['scene_id'],row['part_task'],row['repeat'])
        contract={k:row[k] for k in shared_keys}
        if key in conditions:assert contract==conditions[key],key
        else:conditions[key]=contract
    labels={oid:np.load(REPO/'data/contact_regions/annotations'/f'{oid}.npz')['face_part_ids']
            for oid in {r['object_id'] for r in rows}}
    evaluator=ContactSuccessEvaluator(metric)
    for row in rows:
        ls=labels[row['object_id']]
        assert evaluate(row,ls,.003)==row['task_success']
        row['primary_contact_audit']=evaluator.audit(row)
        row['primary_part_success']=row['primary_contact_audit']['success']
        row['strict_5mm_success']=evaluate(row,ls,.005)
        row['majority_50_success']=evaluate(row,ls,.005,.5)
        row['majority_90_success']=evaluate(row,ls,.005,.9)
        forces=defaultdict(lambda:[0.,0.])
        for sample in row['contact_audit']['samples']:
            item=forces[(sample['step'],sample['finger'])];item[0]+=sample['force_n']
            if sample['surface_distance_m']<=.005 and int(ls[sample['source_face']]) in row['allowed_parts']:
                item[1]+=sample['force_n']
        row['legacy_5mm_target_force_fraction_min_by_finger']={str(f):min(
            (good/total for (step,finger),(total,good) in forces.items() if finger==f and total>0),default=0.)
            for f in (9,10)}
        row['target_force_fraction_min_by_finger']=row['primary_contact_audit']['target_force_fraction_min_by_finger']
        row['target_force_fraction_for_criterion_by_finger']=row['primary_contact_audit']['criterion_force_fraction_by_finger']
        trace=json.loads((base/f"backend_trace_{row['global_trial']:02d}.json").read_text())
        row['contact_timing_s']={k:sum(t.get(k,0.) for t in trace)
            for k in ['pad_evidence_s','finger_guard_s','candidate_pool_s','inference_s','wall_s']}
        row['extra_path_scoring_s']=sum(d.get('path_information',{}).get('additional_scoring_s',0.) for d in row['path_decisions'])
        row['path_choice_changes']=sum(d.get('path_information',{}).get('choice_changed',False) for d in row['path_decisions'])
    (out/'evaluation_records.json').write_text(json.dumps(rows,ensure_ascii=False,indent=2)+'\n')
    methods={};pairs=[]
    for name in NAMES:
        rs=[r for r in rows if r['method']==name]
        if not rs:continue
        ok=[r for r in rs if r['primary_part_success']]
        methods[name]=dict(n=len(rs),pickups=sum(r['physical_success'] for r in rs),
            primary_successes=len(ok),legacy_strict_successes=sum(r['task_success'] for r in rs),
            strict_5mm_successes=sum(r['strict_5mm_success'] for r in rs),
            force_50_successes=sum(r['majority_50_success'] for r in rs),
            force_90_successes=sum(r['majority_90_success'] for r in rs),
            mean_all_s=mean([r['total_task_s'] for r in rs]),
            mean_success_s=mean([r['total_task_s'] for r in ok]),
            mean_frames=mean([r['vgn_calls'] for r in rs]),
            mean_view_decisions=mean([r['view_decisions'] for r in rs]),
            mean_backend_s=mean([r['backend_total_s'] for r in rs]),
            mean_camera_planning_s=mean([r['profile_inclusive_s'].get('feedback_controller.py:plan_ranked_views',0.) for r in rs]),
            mean_camera_motion_phase_s=mean([r['profile_inclusive_s'].get('planned_camera.py:execute_observation_path',0.) for r in rs]),
            mean_grasp_execution_s=mean([r['official'].get('grasp_time',0.) for r in rs]),
            mean_contact_timing_s={k:mean([r['contact_timing_s'][k] for r in rs]) for k in rs[0]['contact_timing_s']},
            mean_endpoint_scoring_s=mean([r['profile_inclusive_s'].get('graspgen_policy.py:gains',0.) for r in rs]),
            mean_extra_path_scoring_s=mean([r['extra_path_scoring_s'] for r in rs]),
            path_choices_changed=sum(r['path_choice_changes'] for r in rs),
            deadlines={str(t):sum(r['primary_part_success'] and r['total_task_s']<=t for r in rs) for t in (20,30,45,60)},
            by_task={task:dict(n=len(sub:=[r for r in rs if r['object_id']+'/'+r['part_task']==task]),
                successes=sum(r['primary_part_success'] for r in sub),pickups=sum(r['physical_success'] for r in sub),
                mean_s=mean([r['total_task_s'] for r in sub])) for task in sorted({r['object_id']+'/'+r['part_task'] for r in rs})})
    key=lambda r:(r['scene_id'],r['part_task'],r['repeat'])
    for left,right in itertools.combinations(methods,2):
        x={key(r):r for r in rows if r['method']==left};y={key(r):r for r in rows if r['method']==right}
        common=sorted(x.keys()&y.keys());both=[k for k in common if x[k]['primary_part_success'] and y[k]['primary_part_success']]
        qdiff=[];odiff=[]
        for k in common:
            qdiff.append(float(np.max(abs(np.asarray(x[k]['audit']['initial_q'])-y[k]['audit']['initial_q']))))
            for ox,oy in zip(x[k]['audit']['initial_objects'],y[k]['audit']['initial_objects']):
                odiff.append(float(np.max(abs(np.r_[ox['pose'][0],ox['pose'][1]]-np.r_[oy['pose'][0],oy['pose'][1]]))))
        detail=[dict(key=k,left_trial=x[k]['global_trial'],right_trial=y[k]['global_trial'],
            left_s=x[k]['total_task_s'],right_s=y[k]['total_task_s'],
            delta_s=y[k]['total_task_s']-x[k]['total_task_s'],
            delta_frames=y[k]['vgn_calls']-x[k]['vgn_calls']) for k in both]
        pairs.append(dict(left=left,right=right,matched=len(common),both_success=len(both),
            left_only=sum(x[k]['primary_part_success'] and not y[k]['primary_part_success'] for k in common),
            right_only=sum(y[k]['primary_part_success'] and not x[k]['primary_part_success'] for k in common),
            mean_right_minus_left_s=mean([p['delta_s'] for p in detail]),
            median_right_minus_left_s=float(np.median([p['delta_s'] for p in detail])) if detail else None,
            mean_right_minus_left_frames=mean([p['delta_frames'] for p in detail]),
            max_initial_joint_difference=max(qdiff,default=None),max_initial_object_component_difference=max(odiff,default=None),
            joint_success_details=detail))
    summary=dict(metric=metric,methods=methods,pairs=pairs,registered_hashes_verified=len(checked),
        shared_configuration_keys_verified=shared_keys,matched_conditions=len(conditions),
        postprocessing_sha256={name:hashlib.sha256(Path(__file__).with_name(name).read_bytes()).hexdigest()
            for name in ('summarize_focused.py','audit_contact_tolerance.py','analyze_graspgen.py','contact_success.py')})
    (out/'optimization_summary.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2)+'\n')
    report(base,rows,summary)
    plot(out,summary)
    print(json.dumps(summary,ensure_ascii=False,indent=2))


def report(base,rows,s):
    fmt=lambda x:'—' if x is None else f'{x:.2f}'
    lines=['# Focused scoring and computation across four configurations','',
        'Each method ran 16 trials covering two objects, two parts per object, two orientations and two repeats. External screens were present and direction was unrestricted. Order was randomized within conditions. Four interface checks are excluded.','',
        describe(s['metric'])+' All arms use the frozen criterion, with the legacy 3 mm rule shown separately.','',
        '| Method | Stable pickup | Primary part success | Legacy strict part success | Mean seconds over attempts | Mean fused frames | Mean view decisions |',
        '|---|---:|---:|---:|---:|---:|---:|']
    for m,v in s['methods'].items():lines.append(f"| {NAMES[m]} | {v['pickups']}/{v['n']} | {v['primary_successes']}/{v['n']} | {v['legacy_strict_successes']}/{v['n']} | {fmt(v['mean_all_s'])} | {fmt(v['mean_frames'])} | {fmt(v['mean_view_decisions'])} |")
    lines+=['','## Paired timing','',
        'Times compare cases that pass the primary rule in both arms. Negative right minus left favors the right. Interpret these conditional times with overall success and deadline counts.','',
        '| Left policy | Right policy | Left only | Right only | Both succeeded | Mean right minus left (s) | Median (s) | Fused frame difference |',
        '|---|---|---:|---:|---:|---:|---:|---:|']
    for p in s['pairs']:lines.append(f"| {NAMES[p['left']]} | {NAMES[p['right']]} | {p['left_only']} | {p['right_only']} | {p['both_success']} | {fmt(p['mean_right_minus_left_s'])} | {fmt(p['median_right_minus_left_s'])} | {fmt(p['mean_right_minus_left_frames'])} |")
    lines+=['','## Task completion by deadline','', '| Method | 20 s deadline | 30 s deadline | 45 s deadline | 60 s deadline |','|---|---:|---:|---:|---:|']
    for m,v in s['methods'].items():lines.append('| '+NAMES[m]+' | '+' | '.join(f"{v['deadlines'][str(t)]}/{v['n']}" for t in (20,30,45,60))+' |')
    lines+=['','## Time breakdown','',
        'Backend time includes contact checks, candidate maintenance and the GPU worker. Avoid counting nested timers twice. Motion overlaps perception.','',
        '| Method | Total backend (s)/Task | Fingertip test | Full finger test | Candidate maintenance | Endpoint score | Extra path score |',
        '|---|---:|---:|---:|---:|---:|---:|']
    for m,v in s['methods'].items():
        c=v['mean_contact_timing_s']
        lines.append(f"| {NAMES[m]} | {fmt(v['mean_backend_s'])} | {fmt(c['pad_evidence_s'])} | {fmt(c['finger_guard_s'])} | {fmt(c['candidate_pool_s'])} | {fmt(v['mean_endpoint_scoring_s'])} | {fmt(v['mean_extra_path_scoring_s'])} |")
    lines+=['','| Method | Camera planning | Camera motion with perception | Grasp execution |','|---|---:|---:|---:|']
    for m,v in s['methods'].items():
        lines.append(f"| {NAMES[m]} | {fmt(v['mean_camera_planning_s'])} | {fmt(v['mean_camera_motion_phase_s'])} | {fmt(v['mean_grasp_execution_s'])} |")
    lines+=['','## Sensitivity to the criterion','', '| Method | Legacy 3 mm, all contacts | Legacy 5 mm, all contacts | Legacy 5 mm / 50% | Primary criterion | Legacy 5 mm / 90% |','|---|---:|---:|---:|---:|---:|']
    for m,v in s['methods'].items():lines.append('| '+NAMES[m]+' | '+' | '.join(str(v[k]) for k in ('legacy_strict_successes','strict_5mm_successes','force_50_successes','primary_successes','force_90_successes'))+' |')
    lines+=['','## Individual trials','', '| ID | Method | Object/Part/Orientation | Repeat | Pickup | Primary part | s | Fused frames | View decisions | Stop reason |','|---|---|---|---:|---|---|---:|---:|---:|---|']
    for r in rows:lines.append(f"| {r['global_trial']} | {NAMES[r['method']]} | {r['scene_id']}/{r['part_task']} | {r['repeat']} | {r['physical_success']} | {r['primary_part_success']} | {r['total_task_s']:.2f} | {r['vgn_calls']} | {r['view_decisions']} | {r['stop_reason']} |")
    phases_path=base/'analysis/phase_contact_audit.json'
    if phases_path.exists():
        phases={r['trial']:r for r in json.loads(phases_path.read_text())}
        lines+=['','## Failures under the primary rule','',
            'Only primary failures appear below. The earlier failure_phases.md uses a 3 mm all-contact rule. Link 8 is the palm, 9/10 are fingers and link 5 is an arm segment. Contact and failure can coincide without a single proven cause.','',
            '| Trial | Method | Direct evidence |','|---|---|---|']
        for r in rows:
            if r['primary_part_success']:continue
            if r['physical_success']:
                f=r.get('target_force_fraction_for_criterion_by_finger',r['target_force_fraction_min_by_finger'])
                reason=f"Pickup with target force fractions of {f['9']:.1%} / {f['10']:.1%}, failed the bilateral requirement."
                if r['majority_50_success']:reason+=' This case would pass at 50%, illustrating criterion sensitivity.'
            else:reason=phases[r['global_trial']]['explanation']
            lines.append(f"| {r['global_trial']} | {NAMES[r['method']]} | {reason} |")
    lines+=['','## Interpretation and checks','',
        '- The reference uses recommended settings in a contemporaneous run. Historical results from 15/16 are kept separate.',
        '- All four arms use shared checks, networks, views, stability and a motion weight of 0.25. Upstream ActiveGrasp is unchanged and excluded from this comparison.',
        '- Compilation preserves contact decisions on static inputs. Online timing can still change the sampled frames and trajectories.',
        '- Source and configuration hashes matched. See optimization_summary.json for paired initial joint and object states.',
        '- Only past and present visible labels and depth enter the planner. Full geometry serves simulation and offline contact auditing.',
        '- Grasp planning keeps the relaxed map and physical collisions. Contacts are reported by phase. Improved avoidance remains unverified.',
        '- Two objects and fixed layouts form the development set. Sixteen attempts/method cannot establish generalization to novel objects or layouts, or statistical significance.',
        '- Frames accumulate continuously. Execution can start as soon as stability and motion checks pass.',
        '- Images/Videos illustrate individual examples. The report uses the complete batch.','']
    (base/'analysis/optimization_report.md').write_text('\n'.join(lines))


def plot(out,s):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.font_manager import FontProperties
    font=FontProperties(family='DejaVu Sans')
    fig,ax=plt.subplots(figsize=(8,4.8))
    for m,v in s['methods'].items():
        ax.plot([20,30,45,60],[v['deadlines'][str(t)]/v['n'] for t in (20,30,45,60)],marker='o',label=NAMES[m])
    ax.set_ylim(0,1.05);ax.set_xlabel('Task deadline (s)',fontproperties=font)
    ax.set_ylabel('Part success by deadline',fontproperties=font)
    ax.set_title('Matched four-arm comparison including failures',fontproperties=font)
    ax.legend(prop=font,loc='lower right');ax.grid(alpha=.25)
    fig.tight_layout();fig.savefig(out/'deadline_success.png',dpi=160);plt.close(fig)


if __name__=='__main__':main()
