"""Second seed, paired proposal-only ablation on all current catalog conditions."""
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
    args=ap.parse_args();out=args.output.resolve()
    subprocess.run([sys.executable,str(Path(__file__).with_name('prepare_observed_motion.py')),
        '--output',str(out),'--arms','hand_sweep'],check=True)
    plan=json.loads((out/'experiment_plan.json').read_text());rows=[]
    for i,template in enumerate(plan['trials']):
        order=['hand_sweep','table_proposals'] if i%2==0 else ['table_proposals','hand_sweep']
        for arm in order:
            row=copy.deepcopy(template)
            row.update(global_trial=len(rows)+1,ablation_arm=arm,table_refinement=arm=='table_proposals',
                       repeat=2,backend_seed=template['backend_seed']+1000)
            rows.append(row)
    plan.update(trials=rows,planned_trials=len(rows),
        experiment='Additional table-aware candidate proposals, paired second seed',
        arm_definition=dict(hand_sweep='Shared stationary initialization, known table, observed-hand soft score .2',
            table_proposals='Identical system plus observed edge/plane-corrected proposals, rescored by same GraspGen'),
        controls='Same objects, scene transforms, physics, known table, labels, GraspGen checkpoints, depth fusion, part NBV, motion weight .25, hand score .2, 12-frame stability, quality .8, planner and execution speeds. Only additional candidate proposals differ. Full-arm motion selection disabled in both rows.',
        proposal_scope='Thin observed regions near the table only. Existing poses can be shifted vertically by <4 cm. Additional top-down anchors cover observed part edges. Robot geometry gives 2 mm palm and 0.5 mm fingertip clearance for NEW proposals; old soft table ranking and allowed light contact are unchanged. No object-specific rules or hidden geometry.',
        limitations='Independent second neural sampling seed; fixed catalog development conditions, no held-out object claim. All new poses still require the original discriminator threshold, bilateral visible label evidence, forbidden-part guard, fixed-pose stability and complete action planning.')
    (out/'experiment_plan.json').write_text(json.dumps(plan,ensure_ascii=False,indent=2)+'\n')
    protocol=json.loads((out/'protocol.json').read_text())
    names=set(protocol['source_sha256'])|{str(Path(__file__).relative_to(ROOT))}
    protocol['source_sha256']={n:hashlib.sha256((ROOT/n).read_bytes()).hexdigest() for n in sorted(names)}
    protocol['plan_sha256']=hashlib.sha256((out/'experiment_plan.json').read_bytes()).hexdigest()
    (out/'protocol.json').write_text(json.dumps(protocol,indent=2)+'\n')
    with zipfile.ZipFile(out/'registered_source.zip','w',zipfile.ZIP_DEFLATED) as z:
        for name in sorted(names):z.write(ROOT/name,name)
    print('Registered',len(rows),'paired proposal trials',out)


if __name__=='__main__':main()
