"""Combine recorded blocks and explicitly retain interrupted scheduled attempts."""
import hashlib
import itertools
import json
import os
import subprocess
import sys
from collections import defaultdict
from pathlib import Path

import numpy as np

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'scripts/part_grasp'))
from audit_contact_tolerance import evaluate
import summarize_catalog as report_module
from summarize_focused import NAMES, mean


def main():
    suite=ROOT/'outputs/catalog_coverage_20261118'
    status=json.loads((suite/'suite_status.json').read_text())
    assert status.get('finished'), 'Wait for all registered attempts, including explicit exceptions.'
    base=suite/'paired_120';plan=json.loads((base/'experiment_plan.json').read_text())
    protocol=json.loads((base/'protocol.json').read_text())
    for name,digest in protocol['source_sha256'].items():
        assert hashlib.sha256((ROOT/name).read_bytes()).hexdigest()==digest,name
    assert hashlib.sha256((base/'experiment_plan.json').read_bytes()).hexdigest()==protocol['plan_sha256']
    metric=json.loads((base/'evaluation_protocol.json').read_text())
    assert hashlib.sha256((base/'evaluation_protocol.json').read_bytes()).hexdigest()==protocol['evaluation_protocol_sha256']
    rows=[];exceptions=[];phases=[]
    for block in status['blocks']:
        folder=ROOT/block['directory']
        for script in ['analyze_graspgen.py','audit_failure_phases.py']:
            with (folder/(script+'.log')).open('w') as log:
                subprocess.run([sys.executable,str(ROOT/'scripts/part_grasp'/script),str(folder)],
                               stdout=log,stderr=subprocess.STDOUT,check=True)
        part_rows=json.loads((folder/'analysis/records.json').read_text())
        mapping={r['global_trial']:r.get('scheduled_trial',r['global_trial']) for r in part_rows}
        for row in part_rows:
            row['block_trial']=row['global_trial'];row['block_directory']=block['directory']
            row['global_trial']=mapping[row['global_trial']];rows.append(row)
        for phase in json.loads((folder/'analysis/phase_contact_audit.json').read_text()):
            phase['trial']=mapping[phase['trial']];phases.append(phase)
        for event in block['exceptions']:
            item=dict(event,block_directory=block['directory'],
                      planned=plan['trials'][event['scheduled_trial']-1])
            exceptions.append(item)
    assert len(rows)+len(exceptions)==len(plan['trials'])==120
    assert {r['global_trial'] for r in rows}.isdisjoint(e['scheduled_trial'] for e in exceptions)
    assert {r['global_trial'] for r in rows}|{e['scheduled_trial'] for e in exceptions}==set(range(1,121))
    labels={oid:np.load(ROOT/'data/contact_regions/annotations'/f'{oid}.npz')['face_part_ids'] for oid in {r['object_id'] for r in rows}}
    for row in rows:
        ls=labels[row['object_id']]
        assert evaluate(row,ls,.003)==row['task_success']
        row['primary_part_success']=evaluate(row,ls,.005,.8)
        row['strict_5mm_success']=evaluate(row,ls,.005)
        row['majority_50_success']=evaluate(row,ls,.005,.5)
        row['majority_90_success']=evaluate(row,ls,.005,.9)
        forces=defaultdict(lambda:[0.,0.])
        for sample in row['contact_audit']['samples']:
            v=forces[(sample['step'],sample['finger'])];v[0]+=sample['force_n']
            if sample['surface_distance_m']<=.005 and int(ls[sample['source_face']]) in row['allowed_parts']:v[1]+=sample['force_n']
        row['target_force_fraction_min_by_finger']={str(f):min((b/a for (step,finger),(a,b) in forces.items() if finger==f and a>0),default=0.) for f in (9,10)}
    methods={}
    for method in (report_module.BASELINE,report_module.FOCUSED):
        rs=[r for r in rows if r['method']==method];errors=[e for e in exceptions if e['planned']['method']==method]
        methods[method]=dict(n=len(rs)+len(errors),completed=len(rs),interrupted=len(errors),
            pickups=sum(r['physical_success'] for r in rs),primary_successes=sum(r['primary_part_success'] for r in rs),
            legacy_strict_successes=sum(r['task_success'] for r in rs),strict_5mm_successes=sum(r['strict_5mm_success'] for r in rs),
            force_50_successes=sum(r['majority_50_success'] for r in rs),force_90_successes=sum(r['majority_90_success'] for r in rs),
            mean_all_s=mean([r['total_task_s'] for r in rs]),mean_frames=mean([r['vgn_calls'] for r in rs]),
            mean_view_decisions=mean([r['view_decisions'] for r in rs]),
            deadlines={str(t):sum(r['primary_part_success'] and r['total_task_s']<=t for r in rs) for t in (20,30,45,60)})
    key=lambda r:(r['scene_id'],r['part_task'],r['repeat'])
    groups={m:{key(r):r for r in rows if r['method']==m} for m in methods}
    a,b=groups[report_module.BASELINE],groups[report_module.FOCUSED]
    keys=sorted({key(r) for r in plan['trials']});both=[k for k in keys if a.get(k,{}).get('primary_part_success') and b.get(k,{}).get('primary_part_success')]
    paired=[k for k in keys if k in a and k in b];qdiff=[];odiff=[]
    for k in paired:
        # Everything except the scoring switches and method ID must match.
        for field in ['backend','backend_seed','allowed_parts','task','stability_window','motion_objective',
                      'finger_contact_guard','support_cost_weight','support_best_stable','fast_contacts',
                      'author_grasp_map','author_complete_approach','author_candidate_limit','contact_path_samples']:
            assert a[k][field]==b[k][field],(k,field)
        qdiff.append(float(np.max(abs(np.asarray(a[k]['audit']['initial_q'])-b[k]['audit']['initial_q']))))
        for x,y in zip(a[k]['audit']['initial_objects'],b[k]['audit']['initial_objects']):
            odiff.append(float(np.max(abs(np.r_[x['pose'][0],x['pose'][1]]-np.r_[y['pose'][0],y['pose'][1]]))))
    pair=dict(left=report_module.BASELINE,right=report_module.FOCUSED,matched=len(keys),both_success=len(both),
        left_only=sum(a.get(k,{}).get('primary_part_success',False) and not b.get(k,{}).get('primary_part_success',False) for k in keys),
        right_only=sum(b.get(k,{}).get('primary_part_success',False) and not a.get(k,{}).get('primary_part_success',False) for k in keys),
        mean_right_minus_left_s=mean([b[k]['total_task_s']-a[k]['total_task_s'] for k in both]),
        max_initial_joint_difference=max(qdiff),max_initial_object_component_difference=max(odiff),
        completed_pairs_checked=len(paired),interrupted_pairs=len(keys)-len(paired),
        left_only_completed_pairs=sum(a[k]['primary_part_success'] and not b[k]['primary_part_success'] for k in paired),
        right_only_completed_pairs=sum(b[k]['primary_part_success'] and not a[k]['primary_part_success'] for k in paired),
        both_failed_completed_pairs=sum(not a[k]['primary_part_success'] and not b[k]['primary_part_success'] for k in paired))
    summary=dict(metric=metric,methods=methods,pairs=[pair],registered_hashes_verified=len(protocol['source_sha256']),
                 development_commit=protocol['development_commit'],attempted=120,completed=len(rows),interruptions=exceptions)
    out=suite/'combined';(out/'analysis').mkdir(parents=True,exist_ok=True)
    for name in ['catalog_coverage.json','scene_setup_audit.json']:
        (out/name).write_bytes((base/name).read_bytes())
    for name,data in [('evaluation_records.json',rows),('phase_contact_audit.json',phases),('optimization_summary.json',summary)]:
        (out/'analysis'/name).write_text(json.dumps(data,ensure_ascii=False,indent=2)+'\n')
    report_module.report(out,rows,summary)
    report_module.plot(out/'analysis',summary)
    # Amend denominators and make incomplete attempts explicit, without fake timings.
    path=out/'analysis/catalog_report.md';text=path.read_text()
    text=text.replace(f'Total {len(rows)} trials,',f'Of 120 registered attempts, {len(rows)} completed and {len(exceptions)} were interrupted.')
    text=text.replace('Mean over all attempts / s','Mean over completed records / s')
    text+='\n## Interrupted attempts\n\n Interrupted trials count as failures and have no imputed times or contact audits. See corrected denominators below. Time pairing requires completion and part success in both arms.\n\n'
    for e in exceptions:text+=f"- Registration ID {e['scheduled_trial']} · {e['planned']['object_name']} / {e['planned']['part_task_name']} / {NAMES[e['planned']['method']]}, {e['error']}, Original record `{e['block_directory']}`.\n"
    task_rows=json.loads((out/'analysis/catalog_task_summary.json').read_text())
    for task in task_rows:
        for m,entry in task['methods'].items():
            count=sum(e['planned']['object_id']==task['object'] and e['planned']['part_task']==task['task'] and e['planned']['method']==m for e in exceptions)
            entry['completed']=entry['n'];entry['interrupted']=count;entry['n']+=count
    (out/'analysis/catalog_task_summary.json').write_text(json.dumps(task_rows,ensure_ascii=False,indent=2)+'\n')
    # Rewrite task table from scheduled denominators, including interrupted cases.
    start=text.index('| Object | Requested part |');end=text.index('\n## Paired results',start)
    table=['| Object | Requested part | Original part successes/attempts (pickups) | Focused part successes/attempts (pickups) | Original mean, complete runs / s | Focused mean, complete runs / s |','|---|---|---:|---:|---:|---:|']
    for t in task_rows:
        rs=[r for r in rows if r['object_id']==t['object'] and r['part_task']==t['task']];title=rs[0]['part_task_name']
        aa,bb=t['methods'][report_module.BASELINE],t['methods'][report_module.FOCUSED]
        table.append(f"| {t['name']} | {title} | {aa['part_successes']}/{aa['n']} ({aa['pickups']}) | {bb['part_successes']}/{bb['n']} ({bb['pickups']}) | {aa['mean_s']:.2f} | {bb['mean_s']:.2f} |")
    path.write_text(text[:start]+'\n'.join(table)+'\n'+text[end:])
    print(json.dumps(dict(methods=methods,pair=pair,interruptions=len(exceptions)),ensure_ascii=False,indent=2))


if __name__=='__main__':main()
