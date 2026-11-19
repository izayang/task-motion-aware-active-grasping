"""Controlled backend/proposal/NBV arms, all using visible-only part inputs."""
import argparse,hashlib,itertools,json,subprocess,sys,zipfile
from pathlib import Path
import numpy as np
sys.path.insert(0,str(Path(__file__).resolve().parents[2]/'src/active_grasp'))
from known_environment import parse_known_table

REPO=Path(__file__).resolve().parents[2];ROOT=REPO
METHODS={
    'vgn_region':('vgn','region','VGN + part-region NBV'),
    'gg_diffusion_region':('diffusion','region','GraspGen diffusion + part-region NBV'),
    'gg_part_region':('part_obb','region','GraspGen + observed-part proposals + part-region NBV'),
    'gg_part_contact':('part_obb','contacts','Same GraspGen backend + candidate-contact NBV'),
    'gg_part_geometry':('part_obb','geometry','Same GraspGen backend + geometry NBV'),
    'gg_region_retry':('part_obb','region','Part-region NBV + up to four stable execution candidates'),
    'gg_contact_retry':('part_obb','contacts','Contact NBV + up to four stable execution candidates'),
    'gg_verify_retry':('part_obb','verify','Speculative contact verification + same four-candidate executor'),
    'gg_contact_complete':('part_obb','contacts','Contact NBV + complete approach + candidate fallback'),
    'gg_region_complete':('part_obb','region','Part-region NBV + complete approach + candidate fallback'),
    'gg_verify_complete':('part_obb','verify','Contact hypothesis verification + complete approach + fallback'),
    'gg_contact_feedback':('part_obb','contacts','Contact NBV + complete approach planning feedback'),
    'gg_region_feedback':('part_obb','region','Region NBV + same complete approach planning feedback'),
    'gg_verify_feedback':('part_obb','verify','Contact hypothesis verification + same planning feedback'),
    'vgn_region_feedback':('vgn','region','VGN + region NBV + same complete approach planning feedback'),
    'gg_contact_nomap':('part_obb','contacts','Contact NBV + complete action feedback; no scene map in grasp planning (physics retained)'),
    'gg_region_nomap':('part_obb','region','Region NBV + same no-scene-map grasp planning'),
    'gg_verify_nomap':('part_obb','verify','Speculative verification + same no-scene-map grasp planning'),
    'vgn_region_nomap':('vgn','region','VGN + region NBV + same no-scene-map grasp planning'),
    'gg_contact_support_nomap':('part_obb','contacts','Same contact NBV and execution; soft observed-table grasp priority'),
    'gg_contact_support_best_nomap':('part_obb','contacts','Same soft table cost; consistent near-best stable selection'),
    'gg_contact_support_best_fast_nomap':('part_obb','contacts','Baseline decisions with accelerated visible-contact and candidate checks'),
    'gg_focus_support_best_fast_nomap':('part_obb','focused','Same accelerated backend; observed-part scale and weak-contact NBV'),
    'gg_path_support_best_fast_nomap':('part_obb','focused','Same weak-contact NBV; two intermediate contact samples on four shortlisted paths'),
}


def main():
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True)
    p.add_argument('--objects',nargs='+',default=['025_mug','043_phillips_screwdriver'])
    p.add_argument('--tasks',nargs='+',default=['handle','body_inner','metal'])
    p.add_argument('--yaw',type=float,nargs='+',default=[0.,90.])
    p.add_argument('--occlusion',nargs='+',default=['external'],choices=['self','external'])
    p.add_argument('--methods',nargs='+',choices=list(METHODS),default=list(METHODS)[:5])
    p.add_argument('--repeats',type=int,default=1);p.add_argument('--seed',type=int,default=2026111801)
    p.add_argument('--finger-contact-guard',action='store_true')
    p.add_argument('--table-source',choices=['known','github_estimate'],default='known')
    p.add_argument('--known-table',type=Path,default=ROOT/'cfg/contact_regions/known_table.json')
    a=p.parse_args();out=a.output.resolve()
    known_table=(parse_known_table(json.loads(a.known_table.read_text()))
                 if a.table_source=='known' else None)
    subprocess.run([sys.executable,str(Path(__file__).with_name('prepare.py')),'--output',str(out),
        '--objects',*a.objects,'--tasks',*a.tasks,'--yaw',*map(str,a.yaw),
        '--occlusion',*a.occlusion,'--methods','part_nbv'],check=True)
    plan=json.loads((out/'experiment_plan.json').read_text());templates=plan['trials'];rows=[]
    rng=np.random.default_rng(a.seed)
    for repeat in range(1,a.repeats+1):
        for template in templates:
            for method in rng.permutation(a.methods):
                backend,information,_=METHODS[str(method)]
                row=dict(template);row.update(method=str(method),backend=backend,information=information,
                    global_trial=len(rows)+1,repeat=repeat,backend_seed=17000+1000*repeat,
                    author_candidate_limit=4 if str(method).endswith(('_retry','_complete','_feedback','_nomap')) else 1,
                    author_complete_approach=str(method).endswith(('_complete','_feedback','_nomap')),
                    author_planning_feedback=str(method).endswith(('_feedback','_nomap')),
                    finger_contact_guard=a.finger_contact_guard,
                    support_cost_weight=10. if '_support_' in str(method) else 0.,
                    support_best_stable='_best_' in str(method),
                    fast_contacts='_fast_' in str(method),
                    contact_path_samples=str(method).startswith('gg_path_'),
                    author_grasp_map='empty_diagnostic' if str(method).endswith('_nomap') else 'local_hulls')
                row.update(known_table_prior=known_table,table_source=a.table_source)
                rows.append(row)
    plan.update(seed=a.seed,trials=rows,planned_trials=len(rows),methods={m:METHODS[m][2] for m in a.methods},
        backend_experiment=True,
        controls='Same visible annotation interface, assets, actual initial reset, TSDF, camera candidates/planner and motion time weight .25. Execution flags and grasp-map policy are explicit in each row; methods with the same flags share their entire execution backend. Physics and self-collision remain active. VGN runs as shadow audit for all GraspGen rows.',
        execution_notes='complete checks full Cartesian approach/retreat before motion and reaches the commanded pose before closure; feedback resumes observation after all candidate plans fail. empty_diagnostic omits environment geometry only for grasp planning, not camera planning or physical simulation. No collision-avoidance claim from these rows.',
        backend_caveat='VGN .9 voxel history versus GraspGen .8 fixed-pose rescore history (both 12 observations). Backend comparison includes required adapters, not network weights alone. GraspGen-only ablations share the complete adapter and stopping rule.',
        success='Offline actual bilateral allowed-part contacts and stable lift; online score alone never counts as success.')
    (out/'experiment_plan.json').write_text(json.dumps(plan,ensure_ascii=False,indent=2)+'\n')
    protocol=json.loads((out/'protocol.json').read_text())
    if known_table is not None:
        protocol['source_sha256'][str(a.known_table.resolve().relative_to(ROOT))]=hashlib.sha256(a.known_table.read_bytes()).hexdigest()
    for path in list((REPO/'src/active_grasp').glob('*.py'))+list(Path(__file__).parent.glob('*.py')):
        protocol['source_sha256'][str(path.relative_to(ROOT))]=hashlib.sha256(path.read_bytes()).hexdigest()
    protocol['plan_sha256']=hashlib.sha256((out/'experiment_plan.json').read_bytes()).hexdigest()
    (out/'protocol.json').write_text(json.dumps(protocol,indent=2)+'\n')
    with zipfile.ZipFile(out/'registered_source.zip','w',zipfile.ZIP_DEFLATED) as archive:
        for name in protocol['source_sha256']:archive.write(ROOT/name,name)
    print('Registered',len(rows),'backend trials',out)


if __name__=='__main__':main()
