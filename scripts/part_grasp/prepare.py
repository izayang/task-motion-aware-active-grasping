"""Register part-conditioned closed-loop trials, including external occlusion."""
import argparse,hashlib,json,subprocess,sys,os
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
import yaml

REPO=Path(__file__).resolve().parents[2];ROOT=REPO
p=argparse.ArgumentParser();p.add_argument('--output',type=Path,required=True)
p.add_argument('--objects',nargs='+',default=['025_mug','043_phillips_screwdriver'])
p.add_argument('--tasks',nargs='+');p.add_argument('--yaw',type=float,nargs='+',default=[0.,90.])
p.add_argument('--occlusion',nargs='+',choices=['self','external'],default=['self','external'])
p.add_argument('--methods',nargs='+',choices=['part_geometry','part_nbv'],default=['part_geometry','part_nbv'])
p.add_argument('--direction',choices=['unconstrained','top','side'],default='unconstrained')
a=p.parse_args();out=a.output.resolve()
subprocess.run([sys.executable,str(REPO/'scripts/contact_smoke/prepare.py'),'--output',str(out),
    '--objects',*a.objects,'--yaw',*map(str,a.yaw)],check=True)
base=json.loads((out/'experiment_plan.json').read_text());trials=[];rng=np.random.default_rng(2026111718)
scene_templates={r['scene_id']:r for r in base['trials']}
for scene_id,template in scene_templates.items():
    annotation=json.loads((REPO/'data/contact_regions/annotations'/f"{template['object_id']}.json").read_text())
    tasks=[t for t in annotation['tasks'] if not a.tasks or t['id'] in a.tasks]
    for occlusion in a.occlusion:
        scene=scene_id+'_'+occlusion
        config=yaml.safe_load(Path(template['config']).read_text())
        if occlusion=='external':
            # Fixed small screen on the initial-camera side. Geometry is part
            # of the scene setup, never supplied to the online part mapper.
            obstacle=out/'occluder';obstacle.mkdir(exist_ok=True)
            (obstacle/'model.urdf').write_text('<robot name="occlusion_screen"><link name="screen"><inertial><mass value="5"/><inertia ixx=".01" ixy="0" ixz="0" iyy=".01" iyz="0" izz=".01"/></inertial><visual><geometry><box size=".04 .10 .18"/></geometry><material name="blue"><color rgba=".15 .35 .7 1"/></material></visual><collision><geometry><box size=".04 .10 .18"/></geometry></collision></link></robot>')
            config['objects'].append(dict(object_id=str(obstacle),rpy=[0.,0.,0.],xyz=[-.085,0.,.09],scale=1.))
        path=out/f'{scene}.yaml';path.write_text(yaml.safe_dump(config))
        for task in tasks:
            for method in rng.permutation(a.methods):
                row=dict(template);row.update(global_trial=len(trials)+1,scene_id=scene,config=str(path),
                    task=a.direction,method=str(method),score_method='contact' if method=='part_nbv' else 'geometry',
                    view_library='wide',recovery=True,part_task=task['id'],part_task_name=task['name'],
                    allowed_parts=task['allowed_parts'],occlusion=occlusion,collision_profile='observed_geometry_only',
                    grasp_execution_profile='activegrasp',repeat=1)
                trials.append(row)
assert trials
plan=dict(seed=2026111718,trials=trials,planned_trials=len(trials),
    scope='Development diagnostic of visible-part grasp constraints and active observation under occlusion; not a benchmark success claim.',
    methods=dict(part_geometry='Observed bilateral part filter + geometry NBV',part_nbv='Same filter/backend/executor + observed-part ROI information NBV'),
    observation_contract='Synchronized depth, first visible target surface part labels, robot camera extrinsics. Accumulate past visible surfaces. No hidden labels or object poses in policy.',
    execution='Author-aligned grasp flow; physical contacts on; no added grasp collision gate.',
    success='Physical stable lift AND all bilateral final contact samples on requested allowed parts; contact ground truth used offline only.',
    limits=['Ideal visible annotation, no learned segmentation or object pose estimation.',
            '12-frame stability and 80-frame cap; frames are not distinct camera poses.',
            'Fixed scenes are pilot diagnostics; part compliance evaluated separately from physical pickup.'])
(out/'experiment_plan.json').write_text(json.dumps(plan,ensure_ascii=False,indent=2)+'\n')
xml=ET.parse(out/'environment.launch')
node=next(n for n in xml.getroot().iter('node') if n.get('name')=='bt_sim')
node.set('launch-prefix',f'python {Path(__file__).parent}/record_adapter.py')
next(n for n in xml.getroot().iter('param') if n.get('name')=='/bt_sim/scene').set('value',trials[0]['config'])
xml.write(out/'environment.launch',encoding='unicode',xml_declaration=True)
protocol=json.loads((out/'protocol.json').read_text())
files=list((REPO/'src/active_grasp').glob('*.py'))+list(Path(__file__).parent.glob('*.py'))+list(Path(__file__).parent.glob('*.sh'))
files+=list(out.glob('*.yaml'))+list(out.glob('*.launch'))+list(out.glob('occluder/*'))
for oid in a.objects:
    files+=list((REPO/'data/contact_regions/simulation'/oid).glob('*'))
    files+=[REPO/'data/contact_regions/annotations'/f'{oid}.{ext}' for ext in ('json','npz')]
for f in files:
    if f.is_file():protocol['source_sha256'][os.path.relpath(f,ROOT)]=hashlib.sha256(f.read_bytes()).hexdigest()
protocol['plan_sha256']=hashlib.sha256((out/'experiment_plan.json').read_bytes()).hexdigest()
(out/'protocol.json').write_text(json.dumps(protocol,indent=2)+'\n')
print('Registered',len(trials),'part trials:',out)
