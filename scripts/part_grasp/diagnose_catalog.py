"""Offline explanation of catalog failures; never changes the frozen metric."""
import json
import sys
from collections import Counter, defaultdict
from pathlib import Path

import numpy as np
import trimesh

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'scripts/part_grasp'))
from audit_contact_tolerance import nearest


def main():
    base=ROOT/'outputs/catalog_coverage_20261118/combined/analysis'
    rows=json.loads((base/'evaluation_records.json').read_text())
    labels={oid:np.load(ROOT/'data/contact_regions/annotations'/f'{oid}.npz')['face_part_ids'] for oid in {r['object_id'] for r in rows}}
    results=[];stability=[]
    for row in rows:
        evidence=[]
        if row['primary_part_success']:
            category='part_success'
        elif row['physical_success']:
            per=defaultdict(lambda:dict(total=0.,outside=0.,unknown=0.))
            for s in row['contact_audit']['samples']:
                f=per[(s['step'],s['finger'])];f['total']+=s['force_n']
                if s['surface_distance_m']>.005:f['unknown']+=s['force_n']
                elif int(labels[row['object_id']][s['source_face']]) not in row['allowed_parts']:f['outside']+=s['force_n']
            if not row['contact_audit']['bilateral_every_audited_frame']:
                evidence.append('missing_bilateral_recorded_contact')
            if any(f['total'] and f['outside']/f['total']>.2 for f in per.values()):
                evidence.append('mapped_nonrequested_contact_exceeds_20_percent')
            if any(f['total'] and f['unknown']/f['total']>.2 for f in per.values()):
                evidence.append('mapping_distance_over_5mm_exceeds_20_percent')
            category='pickup_but_part_audit_failed'
        elif row['official']['result'] in ('pregrasp_execution_failed','approach_execution_failed','grasp_pose_not_reached','retreat_execution_failed'):
            category='grasp_motion_not_completed'
        elif not row['validation_trace']:
            category='no_full_action_check_reached'
        else:category='no_stable_lift_after_search_or_execution'
        results.append(dict(trial=row['global_trial'],method=row['method'],object=row['object_id'],task=row['part_task'],category=category,evidence=evidence,official_result=row['official']['result']))
        obs=row['observation_trace']
        first=next((x for x in obs if x['candidate_count']>0),None)
        stable=next((x for x in obs if x['stable']),None)
        if first and stable:
            stability.append(dict(trial=row['global_trial'],method=row['method'],first_ik_candidate_frame=first['frame'],
                first_stable_frame=stable['frame'],elapsed_between_s=stable['elapsed_s']-first['elapsed_s'],
                primary_success=row['primary_part_success']))
    grouped={m:dict(Counter(x['category'] for x in results if x['method']==m)) for m in sorted({x['method'] for x in results})}
    body=[]
    asset=json.loads((ROOT/'data/contact_regions/simulation/025_mug/asset.json').read_text())
    mesh=trimesh.load(ROOT/asset['source_obj'],process=False,force='mesh');ls=labels['025_mug']
    for row in rows:
        if row['object_id']!='025_mug' or row['part_task']!='body' or not row['physical_success']:continue
        samples=row['contact_audit']['samples'];pts=np.asarray([s['source_point'] for s in samples])
        # Requested-vs-other distance is only a post-hoc ambiguity diagnostic.
        target=np.array([x[1] for x in nearest(mesh.triangles[ls==2],pts)])
        other=np.array([x[1] for x in nearest(mesh.triangles[ls!=2],pts)])
        finger=[]
        for f in (9,10):
            idx=np.array([i for i,s in enumerate(samples) if s['finger']==f]);weights=np.array([samples[i]['force_n'] for i in idx]);total=weights.sum()
            parts=Counter()
            for i in idx:parts[int(ls[samples[i]['source_face']])]+=samples[i]['force_n']
            finger.append(dict(finger=f,aggregate_force_fraction_by_nearest_part={str(p):v/total for p,v in parts.items()},
                target_distance_mm=[float(target[idx].min()*1000),float(target[idx].max()*1000)],
                other_distance_mm=[float(other[idx].min()*1000),float(other[idx].max()*1000)],
                target_minus_other_mm=[float((target-other)[idx].min()*1000),float((target-other)[idx].max()*1000)],
                ambiguous_distance_gap_under_1mm_force_fraction=float(weights[np.abs(target[idx]-other[idx])<.001].sum()/total)))
        body.append(dict(trial=row['global_trial'],method=row['method'],primary_success=row['primary_part_success'],fingers=finger))
    result=dict(scope='Post-hoc diagnostics. Frozen success labels unchanged. Nearest visual labels are an offline mapping of collision-model contacts, not direct semantic force sensors.',
                categories=grouped,records=results,cup_outer_wall_distance_diagnostic=body,
                candidate_to_stable_intervals=stability,
                stability_interpretation='This interval includes genuine observation, candidate changes and verification. It is not automatically wasted or fully recoverable time.')
    (base/'catalog_failure_diagnosis.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    print(json.dumps(dict(categories=grouped,cup_cases=len(body)),ensure_ascii=False,indent=2))


if __name__=='__main__':main()
