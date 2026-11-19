"""Offline feasibility probe: rescored table-aware proposals from visible points."""
import argparse
import json
from pathlib import Path
import sys
from types import ModuleType
import numpy as np
import torch

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'third_party/GraspGen'))
pkg=ModuleType('active_grasp');pkg.__path__=[str(ROOT/'src/active_grasp')];sys.modules['active_grasp']=pkg
from active_grasp.support_grasp_cost import SupportGraspCost
from active_grasp.graspgen_geometry import contact_evidence
from grasp_gen.grasp_server import GraspGenSampler,load_grasp_cfg
from grasp_gen.samplers.graspmoe import _score_grasps_world
from active_grasp.table_candidates import propose as plane_propose
from scipy.spatial.transform import Rotation


def propose(points, labels, allowed, old, table, support):
    selected=points[np.isin(labels,allowed)]
    new=[];sources=[]
    for pose in old:
        _,g=support.evaluate(pose,table)
        shift=max(g['palm_penetration_after_tolerance_m'],g['finger_penetration_after_tolerance_m'])
        if .0001<shift<.04:
            n=pose.copy();n[2,3]+=shift+.0002;new.append(n);sources.append('translated_existing')
    # Spread anchors over the currently observed part, including its edges.
    anchors=[selected[np.argmin(np.linalg.norm(selected[:,:2]-selected[:,:2].mean(axis=0),axis=1))]]
    for _ in range(15):
        d=np.min(np.linalg.norm(selected[:,None,:2]-np.array(anchors)[None,:,:2],axis=2),axis=1)
        if max(d)<.006:break
        anchors.append(selected[np.argmax(d)])
    for a in anchors:
        local=selected[np.linalg.norm(selected[:,:2]-a[:2],axis=1)<.02]
        z=float(np.median(local[:,2]))
        for yaw in np.linspace(0,np.pi,12,endpoint=False):
            c,s=np.cos(yaw),np.sin(yaw)
            for depth in (.09,.10,.107):
                pose=np.eye(4);pose[:3,:3]=[[c,s,0],[s,-c,0],[0,0,-1]]
                pose[:3,3]=[a[0],a[1],z+depth]
                _,g=support.evaluate(pose,table)
                pose[2,3]+=max(g['palm_penetration_after_tolerance_m'],g['finger_penetration_after_tolerance_m'])+.0002
                new.append(pose);sources.append('observed_top_edge')
    return np.array(new),np.array(sources)


def main():
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('clouds',nargs='+',type=Path)
    ap.add_argument('--output',required=True,type=Path);args=ap.parse_args()
    torch.set_num_threads(1);torch.manual_seed(0);np.random.seed(0)
    cfg=load_grasp_cfg(str(ROOT/'data/graspgen/checkpoints/graspgen_franka_panda.yml'))
    cfg.discriminator.checkpoint_object_encoder_pretrained=cfg.eval.checkpoint
    model=GraspGenSampler(cfg);support=SupportGraspCost();results=[]
    for path in args.clouds:
        a=np.load(path);points,labels,allowed=a['points'],a['labels'],a['allowed']
        rotate=Rotation.from_euler('z',-90,degrees=True).as_matrix()
        poses,sources=plane_propose(points,labels,allowed,a['old_poses'],float(a['table_height']),
            support.palm@rotate.T,support.fingers@rotate.T)
        sources=np.asarray(sources)
        evidence=contact_evidence(points,labels,poses,allowed)
        mask=np.array([e['compatible'] for e in evidence]);poses,sources=poses[mask],sources[mask]
        sample=points[np.random.choice(len(points),2048,replace=len(points)<2048)].astype(np.float32)
        center=sample.mean(axis=0);tensor=torch.from_numpy(sample-center).cuda()
        scores=_score_grasps_world(poses,tensor,center,model)
        ids=np.argsort(-scores)[:12]
        result=dict(cloud=str(path),evidence_compatible=len(poses),above_quality_threshold=int((scores>=.8).sum()),
            best=[dict(score=float(scores[i]),source=str(sources[i]),pose=poses[i].tolist()) for i in ids],
            limitation='Single-frame offline neural/visible-contact check; not stable history, IK, complete motion or physical success.')
        results.append(result);print(json.dumps({k:v for k,v in result.items() if k!='best'}),flush=True)
        print('best',[(round(float(scores[i]),3),str(sources[i])) for i in ids[:4]],flush=True)
    args.output.write_text(json.dumps(results,indent=2)+'\n')


if __name__=='__main__':main()
