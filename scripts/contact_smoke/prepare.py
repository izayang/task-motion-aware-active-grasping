"""Register a fixed, unfiltered, single-object capability test; no source copies."""
import argparse, hashlib, json, subprocess, os
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
import yaml

REPO=Path(__file__).resolve().parents[2];ROOT=REPO
p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True)
p.add_argument('--execution-ablation',action='store_true',help='Add development with the author grasp stage')
p.add_argument('--objects',nargs='+');p.add_argument('--yaw',nargs='+',type=float,default=[0.,90.]);a=p.parse_args()
out=a.output.resolve();out.mkdir(parents=True,exist_ok=True)
assert not list(out.iterdir()),'Output must be empty'
catalog=json.loads((REPO/'data/contact_regions/catalog.json').read_text())['objects']
if a.objects:catalog=[x for x in catalog if x['object_id'] in a.objects]
assert catalog
q=[0.,-1.39,0.,-2.36,0.,1.57,.79]
trials=[];rng=np.random.default_rng(2026111707)
methods=['original','current_relaxed']+(['author_aligned'] if a.execution_ablation else [])
for item in catalog:
    oid=item['object_id'];asset=REPO/'data/contact_regions/simulation'/oid
    meta=json.loads((asset/'asset.json').read_text())
    for angle in a.yaw:
        scene=f'{oid}_yaw{int(angle):03d}';config=out/f'{scene}.yaml'
        config.write_text(yaml.safe_dump(dict(center=[.5,0.,.2],q=q,objects=[dict(
            object_id=str(asset),rpy=[0.,0.,angle],xyz=[0.,0.,meta['dimensions_m'][2]/2+.004],scale=1.)])))
        for method in rng.permutation(methods):
            trials.append(dict(global_trial=len(trials)+1,scene_id=scene,object_id=oid,
                object_name=item['name'],task='unconstrained',method=str(method),repeat=1,
                config=str(config),target_index=0,band='none',family=oid,calibration_occlusion=None,
                score_method='original' if method=='original' else 'contact',
                view_library='original' if method=='original' else 'wide',recovery=method!='original',
                lazy_views=False,event_recovery=False,stability_window=12,
                motion_objective=dict(weight=.25,metric='trajectory_time',rule='normalized_difference'),
                collision_profile='author' if method=='original' else 'observed_geometry_only',
                grasp_execution_profile='checked' if method=='current_relaxed' else 'activegrasp'))
plan=dict(seed=2026111707,trials=trials,planned_trials=len(trials),
    scope='Capability diagnostic, not a part-conditioned NBV experiment or reproduction of the paper success table.',
    conditions='One fixed object, no external occluder, actual source scale, two yaw angles, same reset per pair.',
    prescreen='Disable multi-view VGN reset pre-screen for BOTH methods; retain assets even if not graspable.',
    methods=dict(original='Author online policy/controller/executor; fixed test assets and common transport cancellation adapter',
                 current_relaxed='Current 12-frame feedback, all-direction contact information, .25 motion time, relaxed corridor profile'),
    semantics='Part labels are used only after execution to evaluate real finger contacts; never online.',
    success='Target raised >2cm, both fingers in contact at end, >=30 consecutive 60Hz physics steps held above 2cm.',
    source_access='Online algorithms see camera depth and the pre-existing target bounding-box input; no full meshes, object poses or part labels.',
    limits=['Two orientations are exploratory, not a stable success rate.',
            'VHACD collision geometry, declared approximate masses and box inertias; not a calibrated digital twin.',
            'Original uses 0.3m TSDF; oversized tools are retained and clipping will be reported.',
            'Whole-system comparison changes several modules; no causal attribution to NBV or collision relaxation.',
            'No obstruction, contact-region conditioning, natural-language recognition or pose estimation tested.'])
if a.execution_ablation:
    plan['methods']['author_aligned']='Same development observation policy/map/planner/motion cost; replace only grasp validation and execution branch with original local-map/pregrasp/clear/approach/close/lift flow.'
    plan['execution_ablation']=dict(
        changed='Grasp-stage bundle: no target-component gate, no full-action preflight; author local hulls and execution sequence, author 3s pregrasp planning allowance.',
        shared_development='Same RRTConnect camera/grasp planner family, camera map and paths, VGN, task=unconstrained, score=contact, motion time weight=.25, T=12, max80 frames.',
        caveat='This isolates the grasp validation/execution branch, not one collision threshold. Original reference retains its own RRTstar and observation policy.',
        timing='No offline video rendering during trials; repeated fixed scenes are still exploratory.')
(out/'experiment_plan.json').write_text(json.dumps(plan,ensure_ascii=False,indent=2)+'\n')
cfg=yaml.safe_load((Path(os.environ['AG_ENV_ROOT'])/'active-grasp-ros/share/panda_moveit_config/config/ompl_planning.yaml').read_text().replace('$(arg arm_id)','panda'))
alias='RRTstarkConfigDefault'
(out/'planner_alias.yaml').write_text(yaml.safe_dump({'planner_configs':{alias:cfg['planner_configs']['RRTstar']},'panda_arm':{'planner_configs':cfg['panda_arm']['planner_configs']+[alias]}}))
xml=ET.parse(ROOT/'launch/env.launch')
node=next(n for n in xml.getroot().iter('node') if n.get('name')=='bt_sim')
node.set('launch-prefix',f'python {Path(__file__).parent}/record_adapter.py')
ET.SubElement(xml.getroot(),'rosparam',{'command':'load','file':str(out/'planner_alias.yaml'),'ns':'/move_group/planning_pipelines/ompl'})
ET.SubElement(xml.getroot(),'param',{'name':'/bt_sim/scene','value':trials[0]['config']})
xml.write(out/'environment.launch',encoding='unicode',xml_declaration=True)
files=list((REPO/'src/active_grasp').glob('*.py'))+list(Path(__file__).parent.glob('*.py'))+list(Path(__file__).parent.glob('*.sh'))
files += [ROOT/f for f in ['runtime/efficiency/run_trials.py','runtime/efficiency/record_sim.py','runtime/feedback/sim_entry.py','runtime/feedback/audit_policy.py','runtime/baseline/observe_sim.py']]
for item in catalog:files+=list((REPO/'data/contact_regions/simulation'/item['object_id']).glob('*'))
files += list(out.glob('*.yaml'))+list(out.glob('*.launch'))
protocol=dict(plan_sha256=hashlib.sha256((out/'experiment_plan.json').read_bytes()).hexdigest(),
 source_sha256={os.path.relpath(f, ROOT):hashlib.sha256(f.read_bytes()).hexdigest() for f in files if f.is_file()},
 original_commit='f48c5e76f16951f92881fa23b4fa94867afaf664',
 source_storage='Existing dev repo only; hashes, no extra source checkout or source copy.')
# Upstream repository is not an online dependency; source attribution is pinned above.
(out/'protocol.json').write_text(json.dumps(protocol,indent=2)+'\n')
print('Registered',len(trials),'trials:',out)
