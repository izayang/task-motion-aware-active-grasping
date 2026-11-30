"""Registered offline reporting supplement; no controller imports or writes."""
def install(g):
    globals().update({k:v for k,v in g.items() if not k.startswith('__')})
    g.update({k:globals()[k] for k in ['verify_outcome_boundary','supplement_summary','outcome_stats','strict_html','validate_contract','DEFINITIONS']})

DEFINITIONS={
 'primary':'task_success: registered physical pickup AND frozen requested-part contact criterion AND requested direction where applicable. Collision alone does not negate it; clean_task_success additionally excludes registered unintended contacts.',
 'physical':'Original end-of-controller audit: lift > 0.02 m, both finger links 9/10 with recorded force > 0.01 N, consecutive hold >= 30 physics steps. Independently reconstruct at audit.physics_steps; file tail may extend beyond finished.',
 'part':'Frozen part_contact_v3_finger_scale_dominant: final 30 recorded frames, each finger >= 0.5 target-contact force in allowed region or existing finger-scale along-surface boundary neighborhood. No changed tolerance; occasional boundary crossing permitted. Physical failures cannot become task successes.',
 'time':'search_time + grasp_time. Own strict-success, own physical-success, all-attempt and paired common-success cohorts remain distinct.',
 'motion':'Teammate observation_m ends at first executor event; teammate total_joint_rad includes entire recorded stream. Legacy stage-motion excludes initialization/finished. Both definitions retained and explicitly named; joint L2 distance is not energy.',
 'moveit_calls':'Teammate Markdown definition: observation-path planner calls logged as ik_solved (the current port also logs moveit_called). Not total executor/service calls.',
 'actual_motion':'Executor entry plus positive measured seven-joint displacement in active execution physics samples. Start event alone separately reported; magnitude retained, no runtime threshold altered.',
 'bootstrap':'Teammate metric and strict/physical common-success comparisons: 40000 resamples, seed 271202. Retained legacy motion/contact cohorts: 5000; legacy binary and stage-contact comparisons: 10000. Rates and paired means use distinct denominators.',
 'coverage':'20,000 fixed area-weighted annotated-surface samples evaluated with actual depth/labels, aligned target poses, 2 mm visibility tolerance; no hidden mesh fed online. Repeated views and servo drift can add coverage.',
 'scope':'First four arms share teammate v3.3 backend with different view ranking. Fifth ports v3.3 scoring to current backend, with a documented read-only feedback bridge; candidates, stopping and planning differ across backends. Not a single execution-function ablation.',
 'published_reference':'Teammate published v3.3: physical 326/400, own physical mean 19.059 s. Aggregate-only historical reference; no same-version raw case agreement or repeated-run stability verified.',
 'revision':'Original contract and analysis preserved; reporting_policy_amendment_20261130.json supersedes only physical-primary presentation priority. offline_analysis_revision_001.json documents analysis fixes. No simulation rerun.'}

def verify_outcome_boundary(frames,r):
    t=r['audit'];n=t['physics_steps'];by_step={f['step']:f for f in frames}
    assert n in by_step,(r['case_id'],'missing audit step',n)
    f=by_step[n];ti=f['object_uids'].index(f['target_uid']);lift=f['objects'][ti][0][2]-t['target_initial_z_m']
    assert abs(lift-t['final_lift_m'])<1e-10,(r['case_id'],'audit position mismatch')
    prefix=[f for f in frames if f['step']<=n]
    physical=AP.terminal_pickup(prefix,t['target_initial_z_m'])
    assert physical==r['physical_success'],(r['case_id'],'snapshot physical mismatch',physical,r['physical_success'])
    assert r['physical_success']==bool(t['final_lift_m']>.02 and t['both_fingers_final'] and t['consecutive_hold_steps']>=30)
    tail=AP.terminal_pickup(frames,t['target_initial_z_m'])
    return dict(audit_step=n,recording_final_step=frames[-1]['step'],audit_snapshot_lift_m=lift,
        audit_snapshot_physical=physical,recording_tail_physical=tail,discrepancy=physical!=tail,
        post_audit_frames=frames[-1]['step']-n,post_audit_wall_s=frames[-1]['epoch_s']-by_step[n]['epoch_s'],
        post_audit_phases=sorted({f['phase'] for f in frames if f['step']>n}),
        outcome_source='end-of-controller audit, independently matched physics frame',
        part_audit_source='unchanged final 30 recorded frames; gated by registered physical outcome')

def outcome_stats(rows,outcome):
    ok=[r for r in rows if r[outcome]];n=len(rows);k=len(ok)
    fields=['task_s','search_time','grasp_time','observation_m','total_joint_rad','observation_camera_m','observation_joint_rad','execution_joint_rad']
    stats={f:A.stats([r[f] for r in ok]) for f in fields}
    return dict(n=n,successes=k,rate=k/n,wilson95=wilson(k,n),outcome=outcome,
        mean_s=stats['task_s']['mean'],median_s=stats['task_s']['median'],p90_s=stats['task_s']['p90'],
        own_success_distributions=stats,entered=sum(r['entered'] for r in rows),
        post_entry_loss=sum(r['entered'] and not r[outcome] for r in rows))

def supplement_summary(rows):
    outcomes={key:outcome_stats(rows,key) for key in ['task_success','part_success','physical','clean_task_success']}
    return dict(primary_outcome='task_success',strict_task_success_table=outcomes['task_success'],outcomes=outcomes,
        all_attempt_distributions={k:A.stats([r[k] for r in rows]) for k in list(METRICS)+['observation_m','total_joint_rad']},
        strict_success_within_time_s={str(b):sum(r['task_success'] and r['task_s']<=b for r in rows) for b in [20,30,40,45,60]},
        strict_success_contact_descriptives={key:A.stats([fn(r) for r in rows if r['task_success']]) for key,fn in dict(
            peak_force_N=lambda r:max(r['peak_normal_force_N'].values(),default=0.),
            max_penetration_mm=lambda r:max((v['max_penetration_mm'] for v in r['stage_contacts'].values()),default=0.),
            max_screen_translation_m=lambda r:max(r['max_screen_translation_m'],default=0.)).items()})

def strict_html(summaries):
    body='<h2>Primary: strict requested-part task success</h2><p>Correct requested-part contact and stable physical pickup are both required; requested direction must also pass. Incidental obstacle contact is reported separately. Time and motion below use each method’s own strict successes.</p>'
    body+=A.table(['Method','Strict successes','Rate [Wilson 95%]','Mean / median / P90 s','Camera m: mean / median / P90','Joints rad: mean / median / P90'],[
        [NAMES[m],f'{s["successes"]}/{s["n"]}',f'{s["rate"]:.2%} [{s["wilson95"][0]:.2%}, {s["wilson95"][1]:.2%}]',
        ' / '.join(A.fmt(s[k],3) for k in ['mean_s','median_s','p90_s']),
        *[' / '.join(A.fmt(s['own_success_distributions'][field][stat],3) for stat in ['mean','median','p90']) for field in ['observation_m','total_joint_rad']]]
        for m,v in summaries.items() for s in [v['strict_task_success_table']]])
    body+='<p>One current-backend failure (case 264, trial 327) was lifted only after the controller had finished. It remains a failure; the original raw outcome and late recording state are both preserved in strict_audits.json.</p>'
    return body

def validate_contract(groups,summaries,paired,contacts,inventory,views,audits,contract):
    checks={};evidence={};flat=[r for rs in groups.values() for r in rs]
    def check(section,item,condition,source):
        checks.setdefault(section,{})[item]=bool(condition)
        evidence.setdefault(section,{})[item]=source
    for item in contract['required']['primary_and_task']:
        if item in ['rate','wilson95']:ok=all(item in v['outcomes']['task_success'] and item in v['outcomes']['physical'] for v in summaries.values())
        else:ok=all(item in r and r[item] in (0,1,False,True) for r in flat)
        check('primary_and_task',item,ok,'cases.json / summary.groups.*.outcomes')
    for item in contract['required']['teammate_all_attempt']:
        check('teammate_all_attempt',item,all(item in s['teammate_all_attempt'] for s in summaries.values()),'summary.groups.*.teammate_all_attempt; all_attempt_distributions adds mean/median/P90')
    for item in contract['required']['teammate_own_success']:
        check('teammate_own_success',item,all(item in s['teammate_physical_pickup_table'] for s in summaries.values()),'summary.groups.*.teammate_physical_pickup_table; outcomes.*.own_success_distributions adds strict and motion quantiles')
    for item in contract['required']['paired']:
        if item=='scene_matched_success_difference':ok=all('task_success' in p['teammate_metrics'] and 'physical' in p['teammate_metrics'] for p in paired.values())
        elif item=='wins_losses_ties':ok=all({'wins','losses','ties'}<=set(v) for p in paired.values() for v in p['teammate_metrics'].values())
        elif item=='paired_bootstrap95':ok=all('ci95' in v for p in paired.values() for v in p['teammate_metrics'].values())
        else:ok=all(item in p for p in paired.values())
        check('paired',item,ok,'paired.json; 10 matched comparisons, 40000 teammate resamples, legacy counts explicitly labeled')
    for item in contract['required']['subgroups']:
        check('subgroups',item,all(item in r for r in flat),'summary.subgroups.*; physical and strict_task tables for each subgroup')
    for item in contract['required']['previous_backend_and_demo']:
        check('previous_backend_and_demo',item,all(item in r for r in flat),'cases.json; legacy fields retained without silently dropping coverage')
    mapping={'all_cases':'all_cases','both_entered_execution':'both_entered','common_physical_success':'common_success'}
    for item in contract['required']['contacts']:
        if item in mapping:ok=all(mapping[item] in c['cohorts'] for c in contacts.values())
        elif item=='stage_and_reached_stage_denominators':ok=all(all({'all_attempts','reached_episodes','contact_among_reached'}<=set(v) for v in s['stage_contacts'].values()) for s in summaries.values())
        elif item=='nonfinger_contacts':ok=all('nonfinger_contact' in c['cohorts']['all_cases'] for c in contacts.values())
        elif item=='max_penetration_mm':ok=all('max_penetration_mm' in x for r in flat for x in r['stage_contacts'].values())
        else:ok=all(item in r for r in flat)
        check('contacts',item,ok,'contacts.json; cases stage_contacts and summary stage denominators; common_strict_task_success added')
    # Inspect every raw index, not just a representative successful case.
    raw_checks={k:True for k in contract['required']['explanatory_raw']};recording_counts={}
    for method,rs in groups.items():
        count=Counter()
        for r,inv,v in zip(rs,inventory[method],views[method]):
            run=Path(inv['directory']);n=inv['local_trial']
            with np.load(run/f'observations_{n:02d}.npz') as obs:
                for key in ['depths','labels','poses','joints','epochs','intrinsic']:raw_checks[key]&=key in obs.files
                assert obs['depths'].shape==obs['labels'].shape and len(obs['poses'])==r['view_frames']
                assert len(obs['epochs'])==len(obs['joints'])==len(obs['depths'])==r['view_frames']
                inv['observation_shapes']={k:list(obs[k].shape) for k in obs.files};count['observation_frames']+=r['view_frames']
            for name in [f'part_trace_{n:02d}.json',f'backend_trace_{n:02d}.json']:
                data=read(run/name);assert isinstance(data,list) and data
                raw_checks['candidate_and_contact_evidence']&=len(data)>0
            count['cases']+=1;count['physics_frames']+=inv['physics_frames'];count['view_decisions']+=len(v['decisions'])
            raw_checks['stopping_reason']&='stop_reason' in v
            raw_checks['recovery_feedback']&=isinstance(v['feedback_trace'],list)
            raw_checks['execution_validation']&=isinstance(v['validation_trace'],list)
            for d in v['decisions']:
                raw_checks['view_scores_and_chosen_pose']&=all(k in d for k in ['poses','chosen','view_objective']) and 'scores' in d['view_objective']
                raw_checks['planned_paths']&=all('points' in p for p in d['paths'])
            with (run/inv['files'][0]).open() as f:frame=json.loads(next(f))
            raw_checks['physics_contact_points']&='contacts' in frame
            raw_checks['physics_object_poses']&='objects' in frame and 'object_uids' in frame
            raw_checks['physics_robot_joints']&='joints' in frame
            assert r['task_success']<=r['physical'] and r['clean_task_success']<=r['task_success']
        recording_counts[method]=dict(count)
    for item in contract['required']['explanatory_raw']:check('explanatory_raw',item,raw_checks[item],'recording_inventory.json exact source paths/shapes; view_decisions.json; raw physics and part/backend traces')
    bad=[f'{s}.{k}' for s,items in checks.items() for k,ok in items.items() if not ok]
    assert not bad,('metric contract failures',bad)
    discrepancies=[dict(method=m,case_id=a['case_id'],**a['outcome_boundary']) for m,rs in audits.items() for a in rs if a.get('outcome_boundary',{}).get('discrepancy')]
    write(OUT/'outcome_boundary_discrepancies.json',discrepancies)
    write(OUT/'metric_acceptance.json',dict(checks=checks,evidence=evidence,missing=bad,primary_outcome='task_success'))
    return dict(all_contract_items_verified=not bad,metric_acceptance_file='metric_acceptance.json',
        all_contract_fields_present=not bad,recording_counts=recording_counts,primary_outcome='task_success',
        common_strict_collision_verified=all('common_strict_task_success' in c for c in contacts.values()),
        outcome_boundary_discrepancy_count=len(discrepancies),outcome_boundary_discrepancies_documented=True,
        supplementary_analysis_sha256=sha(ROOT/'outputs/lizi_metrics_supplement_20261130.py'))
