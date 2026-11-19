"""Persistent isolated GPU worker. Input: observed target cloud and old poses.

No simulator interface, asset mesh, target pose or invisible label is loaded.
Official fixed gripper geometry/checkpoints are the only model assets.
"""
import argparse
from multiprocessing.connection import Listener
from pathlib import Path
import sys,time,traceback
import numpy as np
import torch

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'third_party/GraspGen'))
from grasp_gen.grasp_server import GraspGenSampler,load_grasp_cfg
from grasp_gen.samplers.graspmoe import _run_obb_branch,_score_grasps_world
sys.path.insert(0,str(ROOT/'src/active_grasp'))
from table_candidates import propose as propose_table_candidates,refine_contacts


def main():
    parser=argparse.ArgumentParser();parser.add_argument('socket');args=parser.parse_args()
    torch.set_num_threads(1)
    cfg=load_grasp_cfg(str(ROOT/'data/graspgen/checkpoints/graspgen_franka_panda.yml'))
    cfg.discriminator.checkpoint_object_encoder_pretrained=cfg.eval.checkpoint
    model=GraspGenSampler(cfg)
    # Warm kernels outside all task timers, using a synthetic sphere, never
    # a test object or a stored hidden surface. Models remain eval-only.
    warm=np.random.default_rng(0).normal(size=(2048,3)).astype(np.float32)
    warm=.04*warm/np.linalg.norm(warm,axis=1,keepdims=True)
    GraspGenSampler.run_inference(warm,model,num_grasps=200,grasp_threshold=-1,
        topk_num_grasps=200,min_grasps=1,max_tries=1,remove_outliers=False)
    with Listener(args.socket,family='AF_UNIX') as listener:
      with listener.accept() as conn:
        while True:
            try:request=conn.recv()
            except EOFError:break
            if request is None:break
            start=time.perf_counter()
            try:
                seed=request['seed'];np.random.seed(seed);torch.manual_seed(seed)
                points=request['points'].astype(np.float32);labels=request['labels']
                ids=np.random.choice(len(points),2048,replace=len(points)<2048)
                sample=points[ids];center=sample.mean(axis=0)
                tensor=torch.from_numpy(sample-center).cuda()
                old=request['old_poses'].astype(np.float32)
                old_scores=_score_grasps_world(old,tensor,center,model)
                poses=np.empty((0,4,4),np.float32);scores=np.empty(0,np.float32)
                sources=[]
                if request['generate']:
                    diff,quality=GraspGenSampler.run_inference(sample,model,num_grasps=200,
                        grasp_threshold=-1,topk_num_grasps=200,min_grasps=1,max_tries=1,remove_outliers=False)
                    poses=diff.cpu().numpy();scores=quality.cpu().numpy();sources=['diffusion']*len(poses)
                    allowed=points[np.isin(labels,request['allowed'])]
                    if request['mode']=='part_obb' and len(allowed)>=12:
                        extra,extra_scores,_,_=_run_obb_branch(allowed,tensor,center,model,
                            num_yaws=36,z_offsets_cm=(-4,-3,-2,-1,0),obb_mode='pca',
                            gripper_width_m=.08,gripper_depth_m=.10527314,skip_obb_rule='auto',
                            obb_density='dense-topandside',obb_position_spacing_m=.01)
                        poses=np.concatenate([poses,extra]);scores=np.r_[scores,extra_scores]
                        sources+=['observed_part_obb']*len(extra)
                    if request.get('table_refinement',False):
                        # New poses are scored by the SAME discriminator;
                        # original candidates and their scores are retained.
                        parents=np.concatenate([old,poses[np.argsort(-scores)[:64]]])
                        extra,extra_sources=propose_table_candidates(points,labels,request['allowed'],parents,
                            request['table_height'],request['palm_vertices'],request['finger_vertices'])
                        extra_scores=_score_grasps_world(extra,tensor,center,model)
                        poses=np.concatenate([poses,extra]);scores=np.r_[scores,extra_scores]
                        sources+=extra_sources
                    if request.get('contact_refinement',False):
                        order=np.argsort(-scores)[:64]
                        parents=np.concatenate([old,poses[order]])
                        parent_scores=np.r_[old_scores,scores[order]]
                        extra,extra_sources=refine_contacts(points,labels,request['allowed'],parents,
                            parent_scores,request['table_height'],request['palm_vertices'],request['finger_vertices'])
                        extra_scores=_score_grasps_world(extra,tensor,center,model)
                        poses=np.concatenate([poses,extra]);scores=np.r_[scores,extra_scores]
                        sources+=extra_sources
                torch.cuda.synchronize()
                conn.send(dict(poses=poses,scores=scores,old_scores=old_scores,
                    elapsed_s=time.perf_counter()-start,sampled_indices=ids,sources=sources))
            except Exception:
                conn.send(dict(error=traceback.format_exc()))


if __name__=='__main__':main()
