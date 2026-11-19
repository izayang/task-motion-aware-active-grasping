"""One extra arm: existing table proposals plus existing full-motion ranking."""
import argparse
import copy
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import zipfile
ROOT=Path(__file__).resolve().parents[2]


def main():
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('--output',required=True,type=Path)
    ap.add_argument('--comparison',required=True,type=Path)
    ap.add_argument('--surface-ablation',action='store_true')
    args=ap.parse_args();out=args.output.resolve()
    subprocess.run([sys.executable,str(Path(__file__).with_name('prepare_table_candidates.py')),
        '--output',str(out)],check=True)
    plan=json.loads((out/'experiment_plan.json').read_text())
    rows=[]
    for i,template in enumerate(r for r in plan['trials'] if r['table_refinement']):
        variants=([False,True] if i%2==0 else [True,False]) if args.surface_ablation else [False]
        for surface in variants:
            r=copy.deepcopy(template)
            r.update(global_trial=len(rows)+1,
                ablation_arm='combined_surface_preference' if surface else 'combined_proposals_motion',
                support_surface_preference=surface,observed_motion_selection=True)
            rows.append(r)
    plan.update(trials=rows,planned_trials=len(rows),experiment='Combine previously tested proposal and motion ranking modules',
        arm_definition=dict(combined_proposals_motion='Same table-aware proposals and hand score .2; enable existing full-arm path soft score .3',
            combined_surface_preference='Identical combined method; table cost has zero penetration dead zone, still soft and weight 10'),
        comparison_batch=str(args.comparison.resolve()),comparison_arm='table_proposals',
        controls='Same second seeds, scene contents, task labels, candidate generation, hand score, known table, stationary setup, quality .8, 12-frame stability, four-candidate cap, planning and execution speed. Combined_proposals_motion differs from prior table_proposals only by full-arm motion ranking. Within this batch, only the table-cost dead zone differs; penalty weight remains 10, physical settings and evaluation tolerances unchanged.',
        limitations='Prior-batch comparison is sequential; within-batch surface ablation rotates arm order. Asynchronous sensing and planning produce trial variability. No hard collision rejection or continuous collision certificate.')
    (out/'experiment_plan.json').write_text(json.dumps(plan,ensure_ascii=False,indent=2)+'\n')
    protocol=json.loads((out/'protocol.json').read_text());names=set(protocol['source_sha256'])
    names.add(str(Path(__file__).relative_to(ROOT)))
    protocol['source_sha256']={n:hashlib.sha256((ROOT/n).read_bytes()).hexdigest() for n in sorted(names)}
    protocol['plan_sha256']=hashlib.sha256((out/'experiment_plan.json').read_bytes()).hexdigest()
    (out/'protocol.json').write_text(json.dumps(protocol,indent=2)+'\n')
    with zipfile.ZipFile(out/'registered_source.zip','w',zipfile.ZIP_DEFLATED) as z:
        for name in sorted(names):z.write(ROOT/name,name)
    print('Registered',len(rows),'combined trials',out)


if __name__=='__main__':main()
