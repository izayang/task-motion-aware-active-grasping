"""Audit observation budgets and development-only camera/affordance measurements."""
import hashlib
import json
import math
import os
import random
import sys
from pathlib import Path

import numpy as np
import pybullet as p
import torch
import yaml
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
AUTHOR = ROOT / 'baseline/GCNGrasp-VP'
STRICT = ROOT / 'results/strict_main_20261127'
DEV = ROOT / 'outputs/proposal_paired_20261127'
sys.path[:0] = [str(AUTHOR), str(ROOT/'scripts/part_grasp'), str(ROOT/'third_party/robot_helpers')]
from gcngrasp.model.gcngrasp_v2 import GCNGraspV2
from robot_helpers.bullet import BtCamera
from robot_helpers.spatial import Transform, look_at
from trac_ik_python.trac_ik import IK
from visible_sensor import VisiblePartRenderer


def read(path):
    return json.loads(path.read_text())


def budgets():
    outcomes = {(r['arm'], r['case_id'], r['seed']): r for r in read(STRICT/'final_trials.json')}
    rows = []
    for batch in (1, 2):
        for r in read(ROOT/f'outputs/strict_main_20261127/batch{batch}/trial_records.json'):
            arm = r['ablation_arm']
            if arm in ('G2', 'G4'):
                requests = sum(d['chosen'] is not None and 'execution' in d for d in r['path_decisions'])
                result = outcomes[arm, r['case_id'], r['run_seed']]
                rows.append(dict(arm=arm, case=r['case_id'], seed=r['run_seed'], band=r['band'],
                                 requests=requests, decisions=len(r['path_decisions']), success=result['task_success']))
    assert len({(r['arm'],r['case'],r['seed']) for r in rows}) == len(rows) == 120
    return rows


def fixtures():
    for oid, ids, synset, verb in [
        ('025_mug', [191,203,219], 'mug.n.04','pour'),
        ('polyhaven_wooden_spoon',[349,352,366],'wooden_spoon.n.02','scoop')]:
        for i in ids:
            yield i, oid, synset, verb, yaml.safe_load((DEV/f'pilot_{i}_{oid}.yaml').read_text())
    suite = read(ROOT/'benchmarks/occlusion/multi400.json')
    frozen = read(STRICT/'registration.json')['layouts']
    excluded = {v[k] for v in frozen for k in ('case_id','source_case_id')}
    for band in ('light','moderate','heavy'):
        options = [v for v in suite['trials'] if v['object_id']=='043_phillips_screwdriver'
                   and v['part_task']=='handle' and v['band']==band and v['case_id'] not in excluded
                   and v['case_origin']=='previous100_geometry']
        r = min(options,key=lambda v:v['case_id'])
        yield r['case_id'],r['object_id'],'screwdriver.n.01','screw',suite['scenes'][r['scene_id']]


def load_model():
    cache = ROOT/'.local/baseline/models/gcngrasp-v2'
    ckpt = cache/'checkpoints/best.ckpt'
    assert hashlib.sha256(ckpt.read_bytes()).hexdigest()=='9bbb1773e1419346278c3b08e4d52f0d4b65299d1ef6f72917bba915774e4503'
    os.chdir(AUTHOR)  # The author's graph configuration uses relative paths.
    model = GCNGraspV2(yaml.safe_load((cache/'model_v2aff.yaml').read_text()))
    weights=torch.load(ckpt,weights_only=True,map_location='cpu')['state_dict']
    model.load_state_dict({k.removeprefix('model.'):v for k,v in weights.items()})
    return model.eval()


def hotspot(model, xyz, labels, synset, verb):
    # Match the official minimum point count and interpolation on visible pixels.
    rng = np.random.default_rng(203)
    if len(xyz)==0:
        return dict(points=0,handle=0,top=0,hits=0)
    import open3d as o3d
    n = max(1024,min(len(xyz)//2,4096))
    if n > len(xyz):
        inp = xyz[np.r_[np.arange(len(xyz)),rng.choice(len(xyz),n-len(xyz))]]
    else:
        cloud = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(xyz))
        inp = np.asarray(cloud.farthest_point_down_sample(n).points)
    random.seed(203)
    np.random.seed(203)
    torch.manual_seed(203)
    with torch.inference_mode():
        field = model(torch.tensor(inp,dtype=torch.float32)[None],None,[synset],[verb])['affordance']
    pos = field['xyz'][0].numpy()
    scores = field['score'][0].numpy()
    assert np.isfinite(pos).all() and np.isfinite(scores).all()
    _, idx = cKDTree(pos).query(xyz,k=4)
    interp = scores[idx].mean(axis=1)
    # Randomize ties independently of raster order, using the recorded seed.
    order = np.lexsort((rng.permutation(len(xyz)), -interp))
    top = order[:math.ceil(len(xyz)*.2)]
    return dict(points=len(xyz),handle=int(sum(labels==1)),unknown=int(sum(labels==0)),
                top=len(top),hits=int(sum(labels[top]==1)))


def measure(case, oid, synset, verb, scene, model, solver):
    p.resetSimulation()
    urdf = ROOT/'assets/franka/panda_arm_hand.urdf'
    arm=p.loadURDF(str(urdf),useFixedBase=True)
    def set_q(q):
        for j,angle in enumerate(q):
            p.resetJointState(arm,j,angle)
    q=scene['q']
    set_q(q)
    for j in (9,10):
        p.resetJointState(arm,j,.04)
    center=np.array(scene['center'])
    table=p.loadURDF(str(ROOT/'assets/plane/model.urdf'),center,globalScaling=.3)
    ids=[p.loadURDF(str(ROOT/o['object_id']/'model.urdf'),center+o['xyz'],
                    Rotation.from_euler('xyz',o['rpy'],degrees=True).as_quat(),globalScaling=o['scale'])
         for o in scene['objects']]
    sensor=VisiblePartRenderer(ROOT/'data/contact_regions/simulation'/oid,ids[0])
    cam=BtCamera(320,240,.96,.01,1.,arm,11,renderer=p.ER_TINY_RENDERER)
    bbox=np.array(p.getAABB(ids[0]))
    focus=bbox.mean(axis=0)
    radius=.3+np.diff(bbox[:,2])[0]/2
    def pose():
        st=p.getLinkState(arm,11,computeForwardKinematics=True)
        return Transform(Rotation.from_quat(st[5]),st[4])
    def capture():
        x=pose()
        _,d,m=cam.get_image(x)
        yy,xx=np.nonzero(m==ids[0])
        labels=sensor.label_visible(d,m,x,cam.intrinsic)[yy,xx]
        z=d[yy,xx]
        intr=cam.intrinsic
        xyz=x.apply(np.c_[(xx-intr.cx)*z/intr.fx,(yy-intr.cy)*z/intr.fy,z])
        return hotspot(model,xyz,labels,synset,verb)
    first=pose()
    ref=cam.get_image(first)[1]
    changed=sum(not np.array_equal(cam.get_image(first)[1],ref) for _ in range(79))
    views=[dict(view='initial',**capture())]
    route=[90,135,180,225]
    az=np.degrees(np.arctan2(*(first.translation-focus)[:2][::-1]))
    if abs((az-route[-1]+180)%360-180)<abs((az-route[0]+180)%360-180):
        route.reverse()
    for phi in route:
        a=np.radians(phi)
        theta=np.radians(45 if phi==180 else 60)
        eye=focus+radius*np.array([np.sin(theta)*np.cos(a),np.sin(theta)*np.sin(a),np.cos(theta)])
        x=look_at(eye,focus,[1.,0.,0.])
        sol=solver.get_ik(list(q),*x.translation,*x.rotation.as_quat())
        if sol is None:
            views.append(dict(view=phi,status='ik_failed'))
            continue
        set_q(sol)
        if any(p.getClosestPoints(arm,b,0.) for b in [table,*ids]):
            set_q(q)
            views.append(dict(view=phi,status='endpoint_blocked'))
            continue
        q=sol
        views.append(dict(view=phi,status='endpoint_clear',**capture()))
    return dict(case=case,object=oid,task=verb,fixed_depth_changed=changed,route=route,radius_m=radius,views=views)


def main():
    torch.set_num_threads(2)
    rows=budgets()
    model=load_model()
    solver=IK('panda_link0','camera_depth_optical_frame',
              urdf_string=(ROOT/'assets/franka/panda_arm_hand.urdf').read_text())
    p.connect(p.DIRECT)
    try:
        dev=[measure(*args,model,solver) for args in fixtures()]
    finally:
        p.disconnect()
    out=ROOT/'baseline/observation_preflight.json'
    out.write_text(json.dumps(dict(budgets=rows,development=dev),indent=2)+'\n')


if __name__=='__main__':
    main()
