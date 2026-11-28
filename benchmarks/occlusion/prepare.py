"""Materialize the saved cases without regenerating scenes or changing labels."""
import argparse
import copy
import hashlib
import json
import os
from pathlib import Path
import shutil
import subprocess
import xml.etree.ElementTree as ET
import zipfile
import yaml

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[1]


def sha(path):return hashlib.sha256(path.read_bytes()).hexdigest()


def check_assets():
    for name,digest in json.loads((HERE/'checksums.json').read_text()).items():
        if sha(HERE/name)!=digest:raise ValueError('Saved fixture changed: '+name)
    assets=json.loads((HERE/'assets.json').read_text())
    for name,digest in assets['sha256'].items():
        if not (ROOT/name).exists() or sha(ROOT/name)!=digest:
            raise ValueError('Required original asset missing or changed: '+name)
    for name,expected in assets['normalized_urdf'].items():
        tree=ET.parse(ROOT/name)
        for mesh in tree.iter('mesh'):mesh.set('filename',Path(mesh.get('filename')).name)
        if ET.tostring(tree.getroot(),encoding='unicode')!=expected:
            raise ValueError('Original physics model changed: '+name)
    return assets


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--suite',choices=['single100','multi50','multi400'],required=True)
    parser.add_argument('--method',choices=['geometry','region','focused','coupled'],
                        help='Override only the view policy; keep the current shared backend')
    parser.add_argument('--output',type=Path)
    parser.add_argument('--check-only',action='store_true')
    args=parser.parse_args()
    assets=check_assets()
    fixture=json.loads((HERE/(args.suite+'.json')).read_text())
    if args.check_only:
        print('Verified',args.suite,len(fixture['trials']),'saved scenes and original assets');return
    if args.output is None:parser.error('--output is required unless --check-only')
    materialize(fixture, assets, args.output.resolve(), args.suite, args.method)


def materialize(fixture, assets, out, suite, method=None, trial_overrides=None, gui=True):
    """Register the actual scenes, sources and trial settings before running."""
    out.mkdir(parents=True,exist_ok=False)
    # Relocate URDF mesh references without mutating the installed object models.
    relocated={}
    for name,xml in assets['normalized_urdf'].items():
        source=(ROOT/name).parent;destination=out/'assets'/source.name
        destination.mkdir(parents=True)
        tree=ET.ElementTree(ET.fromstring(xml))
        for mesh in tree.iter('mesh'):mesh.set('filename',str(source/mesh.get('filename')))
        tree.write(destination/'model.urdf',encoding='utf-8',xml_declaration=True)
        shutil.copy2(source/'asset.json',destination/'asset.json')
        relocated[str(source.relative_to(ROOT))]=str(destination)
    rows=copy.deepcopy(fixture['trials'])
    preset=json.loads((ROOT/'cfg/contact_regions/approach_repair.json').read_text())
    defaults=preset['runtime_overrides']
    for index, row in enumerate(rows):
        # Saved geometry, tasks, order and seeds stay fixed; the existing entry
        # point runs the current published configuration, not stale switches.
        row.update(defaults)
        if method:
            row.update(method=method, information='focused' if method=='coupled' else method,
                       coupled_observation_action=method=='coupled')
        if trial_overrides is not None:
            row.update(trial_overrides[index])
        scene=copy.deepcopy(fixture['scenes'][row['scene_id']])
        for obj in scene['objects']:
            name=obj['object_id'];obj['object_id']=relocated.get(name,str(ROOT/name))
        path=out/row['config'];path.write_text(yaml.safe_dump(scene))
        row['config']=str(path)
    plan={k:v for k,v in fixture.items() if k not in ('scenes','trials')}
    plan.update(trials=rows,planned_trials=len(rows),experiment=preset['name']+' / '+suite,
        algorithm_commit=subprocess.check_output(['git','rev-parse','HEAD'],cwd=ROOT,text=True).strip(),
        algorithm_note='Runs the checked-out implementation with the saved trial parameters; does not switch Git versions.',
        view_policy='per_trial' if trial_overrides is not None else method or defaults.get('method'),
        case_execution_order=[r['case_id'] for r in rows])
    (out/'experiment_plan.json').write_text(json.dumps(plan,ensure_ascii=False,indent=2)+'\n')
    launch=ET.parse(ROOT/'launch/env.launch')
    node=next(n for n in launch.iter('node') if n.get('name')=='bt_sim')
    node.set('launch-prefix',f'python {HERE}/record_adapter.py')
    ET.SubElement(node,'param',name='gui',value=str(gui).lower(),type='bool')
    for param in list(launch.getroot()):
        if param.tag=='param' and param.get('name')=='/bt_sim/scene':launch.getroot().remove(param)
    ET.SubElement(launch.getroot(),'rosparam',command='load',file=str(HERE/'planner_alias.yaml'),ns='/move_group/planning_pipelines/ompl')
    ET.SubElement(launch.getroot(),'param',name='/bt_sim/scene',value=rows[0]['config'])
    launch.write(out/'environment.launch',encoding='utf-8',xml_declaration=True)
    # Capture the actual implementation used, including dirty source, so a run
    # cannot be mistaken for the historical reference merely by its Git HEAD.
    paths=set()
    if trial_overrides is not None:
        shutil.copyfile(ROOT/'cfg/contact_regions/evaluation.json',out/'evaluation_protocol.json')
    for directory in ['src/active_grasp','runtime','scripts/part_grasp','benchmarks/occlusion','cfg']:
        paths.update(p for p in (ROOT/directory).rglob('*') if p.is_file() and p.suffix in ('.py','.sh','.json','.npz','.yaml','.urdf'))
    paths.update(ROOT/name for name in assets['sha256'])
    paths.update(p for p in out.rglob('*') if p.is_file())
    hashes={os.path.relpath(p,ROOT):sha(p) for p in sorted(paths)}
    protocol=dict(source_sha256=hashes,plan_sha256=sha(out/'experiment_plan.json'),
        frozen_annotation_directory=str(HERE/'annotations'),reference_algorithm_commit=fixture['reference_algorithm_commit'])
    if trial_overrides is not None:
        protocol['evaluation_protocol_sha256']=sha(out/'evaluation_protocol.json')
    (out/'protocol.json').write_text(json.dumps(protocol,indent=2)+'\n')
    with zipfile.ZipFile(out/'registered_source.zip','w',zipfile.ZIP_DEFLATED) as archive:
        for name in hashes:archive.write(ROOT/name,name)
        # Existing offline contact auditor recognizes these annotation aliases.
        for path in (HERE/'annotations').iterdir():
            archive.write(path,'data/contact_regions/annotations/'+path.name)
    print('Prepared',len(rows),'unchanged scenes:',out)
    print('Run: bash scripts/part_grasp/run.sh',out,'11840')


if __name__=='__main__':main()
