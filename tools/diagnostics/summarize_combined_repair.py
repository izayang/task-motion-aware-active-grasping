"""Within-batch support-cost ablation and sequential motion-combination check."""
import argparse
from collections import Counter
import json
import hashlib
from pathlib import Path
import statistics
import numpy as np
import yaml

NAMES={'combined_proposals_motion':'Proposal refinement + full-arm cost',
       'combined_surface_preference':'Combined + surface contact preference'}


def scene_contents(path):
    """Compare scene values and copied asset bytes, not batch-local paths."""
    path=Path(path)
    def normalize(value):
        if isinstance(value,dict):return {k:normalize(v) for k,v in value.items()}
        if isinstance(value,list):return [normalize(v) for v in value]
        if isinstance(value,str) and value.startswith(str(path.parent)+'/'):
            asset=Path(value)
            files=[asset] if asset.is_file() else sorted(p for p in asset.rglob('*') if p.is_file())
            assert files, f'Missing copied scene asset: {asset}'
            return dict(batch_asset=str(asset.relative_to(path.parent)),
                sha256={str(p.relative_to(path.parent)):hashlib.sha256(p.read_bytes()).hexdigest() for p in files})
        return value
    return normalize(yaml.safe_load(path.read_text()))


def stats(rs,motion,excluded):
    times=[r['total_task_s'] for r in rs]
    flagged=[r['global_trial'] for r in rs if r['primary_part_success'] and motion[r['global_trial']]['status']=='review_required']
    return dict(n=len(rs),physical_pickup=sum(r['physical_success'] for r in rs),
        part_success=sum(r['primary_part_success'] for r in rs),
        part_success_after_recorded_motion_review=sum(r['primary_part_success'] and r['global_trial'] not in excluded for r in rs),
        unflagged_part_success=sum(r['primary_part_success'] and motion[r['global_trial']]['status']!='review_required' for r in rs),
        successes_requiring_motion_review=flagged,mean_s=statistics.mean(times),median_s=statistics.median(times),
        p90_s=float(np.percentile(times,90)),mean_frames=statistics.mean(r['vgn_calls'] for r in rs),
        unflagged_successes_by_30s=sum(r['primary_part_success'] and r['total_task_s']<=30 and motion[r['global_trial']]['status']!='review_required' for r in rs),
        results=dict(Counter(r['official']['result'] for r in rs)))


def main():
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('batch',type=Path)
    args=ap.parse_args();b=args.batch.resolve();out=b/'analysis'
    rows=json.loads((out/'records.json').read_text());plan=json.loads((b/'experiment_plan.json').read_text())
    assert len(rows)==len(plan['trials'])==44
    for a,c in zip(plan['trials'][::2],plan['trials'][1::2]):
        assert {k:v for k,v in a.items() if k not in ('global_trial','ablation_arm','support_surface_preference')}=={k:v for k,v in c.items() if k not in ('global_trial','ablation_arm','support_surface_preference')}
    motion={r['global_trial']:r for r in json.loads((out/'target_motion_audit.json').read_text())}
    review=out/'disturbance_review.json'
    excluded={r['global_trial'] for r in json.loads(review.read_text())['cases']
        if r['decision']=='not_accepted_as_undisturbed_task_success'} if review.exists() else set()
    methods={a:stats([r for r in rows if r['ablation_arm']==a],motion,excluded) for a in NAMES}
    key=lambda r:(r['scene_id'],r['part_task'])
    base={key(r):r for r in rows if r['ablation_arm']=='combined_proposals_motion'}
    changed={key(r):r for r in rows if r['ablation_arm']=='combined_surface_preference'}
    success=lambda r:r['primary_part_success'] and motion[r['global_trial']]['status']!='review_required'
    pairs=dict(gained=[list(k) for k in base if not success(base[k]) and success(changed[k])],
        lost=[list(k) for k in base if success(base[k]) and not success(changed[k])],
        maximum_initial_object_translation_difference_m=max(float(np.linalg.norm(np.array(x['pose'][0])-y['pose'][0])) for k in base for x,y in zip(base[k]['audit']['initial_objects'],changed[k]['audit']['initial_objects'])))
    prior_b=Path(plan['comparison_batch'])
    prior=[r for r in json.loads((prior_b/'analysis/records.json').read_text()) if r['ablation_arm']=='table_proposals']
    old={key(r):r for r in prior}
    for k,a in base.items():
        c=old[k]
        assert a['backend_seed']==c['backend_seed']
        assert scene_contents(a['config'])==scene_contents(c['config']),k
        for name in ('known_table_prior','allowed_parts','stability_window','support_cost_weight',
                     'observed_sweep_weight','table_refinement','author_candidate_limit','author_grasp_map'):
            assert a[name]==c[name],(k,name)
    summary=dict(methods=methods,within_batch_surface_pairs=pairs,
        manually_excluded_success_trials=sorted(excluded),manual_motion_review_available=review.exists(),
        sequential_comparison=dict(batch=str(prior_b),arm='table_proposals',matched_conditions=len(old),
            caution='Sequential same-seed development comparison; no randomized interleaving across batches.'),
        motion_review_caution='Unflagged success means no >10 mm or >15 deg pre-closure review trigger; it is not a certificate of zero motion. Review flagged successes before counting them acceptable.')
    (out/'combined_summary.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2)+'\n')
    lines=['# Combined proposals, full-arm ranking and table tolerances','',
        'Both arms use table-aware proposals and soft full-arm path scores. Only the table tolerance changes, from 3 mm at the palm and 5 mm at the fingers to zero. Weight stays at 10. Table contact adds no hard rejection. Part and pickup rules remain fixed.',
        'A tip 1 mm below the plane costs about 0.005 in priority. The task can still succeed.',
        '', '| Setting | Pickup | Compliant pickup | After excluding verified disturbance | Mean over all attempts | Median |', '|---|---:|---:|---:|---:|---:|']
    for a,s in methods.items():lines.append(f"| {NAMES[a]} | {s['physical_pickup']}/{s['n']} | {s['part_success']}/{s['n']} | {s['part_success_after_recorded_motion_review']}/{s['n']} | {s['mean_s']:.2f}s | {s['median_s']:.2f}s |")
    lines+=['','Review cases with a shift of 10 mm or a rotation of 15° for possible disturbance. These flags do not imply failure. Full physics/part outcomes and continuous displacement remain available.',
        '', '| ID | Condition/Part | Setting | Compliant pickup | Time | Execution result | Preclosure displacement/Rotation |', '|---:|---|---|---|---:|---|---:|']
    for r in rows:
        n=r['global_trial'];m=motion[n]['grasp_approach_maximum']
        lines.append(f"| {n} | {r['scene_id']} / {r['part_task']} | {NAMES[r['ablation_arm']]} | {r['primary_part_success']} | {r['total_task_s']:.2f}s | {r['official']['result']} | {m['translation_m']*1000:.1f} mm / {m['rotation_deg']:.1f}° |")
    (out/'combined_report.md').write_text('\n'.join(lines)+'\n')
    print(json.dumps(summary,ensure_ascii=False,indent=2))


if __name__=='__main__':main()
