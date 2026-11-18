"""OFFLINE ONLY: best-information diagnosis, never an online policy input.

Remove external occluders and render 32 ideal views without arm reachability
constraints. This separates insufficient observed geometry from a grasp
representation/filter bottleneck. Results are NOT executable-system success.
"""
import argparse
import json
import sys
from pathlib import Path
import numpy as np
import pybullet as p
from robot_helpers.spatial import Transform, look_at
from vgn.perception import UniformTSDFVolume
from vgn.detection import VGN
import active_grasp

ROOT=Path(__file__).resolve().parents[2]
active_grasp.__path__.append(str(ROOT/'src/active_grasp'))
sys.path.insert(0,str(ROOT/'runtime/occlusion_v2'))
from replay import Replay
from visible_sensor import VisiblePartRenderer
from active_grasp.part_task import ObservedPartMap,PartTask,prediction_contacts


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('run',type=Path)
    parser.add_argument('--trials',type=int,nargs='+',required=True)
    args=parser.parse_args();base=args.run.resolve()
    rows={r['global_trial']:r for r in json.loads((base/'trial_records.json').read_text())}
    vgn=VGN(ROOT/'third_party/vgn/assets/models/vgn_conv.pth')
    out=base/'analysis/oracle_geometry';out.mkdir(exist_ok=True)
    results=[];p.connect(p.DIRECT)
    try:
        for trial in args.trials:
            row=rows[trial];world=Replay(row['config'])
            with (base/f'physics_trial_{trial:02d}.jsonl').open() as f:first=json.loads(next(f))
            world.apply(first)
            sensor=VisiblePartRenderer(ROOT/'data/contact_regions/simulation'/row['object_id'],world.objects[0])
            for uid in world.objects[1:]:p.removeBody(uid)
            p.removeBody(world.arm)
            mn,mx=np.asarray(row['audit']['bbox_min']),np.asarray(row['audit']['bbox_max'])
            center=(mn+mx)/2
            origin=Transform.from_translation(np.r_[center[:2]-.15,mn[2]-.05])
            volume=UniformTSDFVolume(.3,40);memory=ObservedPartMap();frames=[]
            task=PartTask(row['part_task'],tuple(row['allowed_parts']))
            for theta in np.deg2rad([20,45,70,90]):
                for phi in np.deg2rad(np.arange(0,360,45)):
                    eye=center+.32*np.array([np.sin(theta)*np.cos(phi),np.sin(theta)*np.sin(phi),np.cos(theta)])
                    pose=look_at(eye,center,[0,0,1])
                    _,depth,mask=world.camera.get_image(pose)
                    labels=sensor.label_visible(depth,mask,pose,world.camera.intrinsic)
                    volume.integrate(depth,world.camera.intrinsic,pose.inv()*origin)
                    memory.integrate(depth,labels,pose.as_matrix(),world.camera.intrinsic)
                    frames.append(dict(pose=pose.as_matrix().tolist(),allowed_pixels=int(np.isin(labels,task.allowed_parts).sum())))
            grid=volume.get_grid();pred=vgn.predict(grid)
            keep,meta=prediction_contacts(pred,volume.voxel_size,origin.as_matrix(),memory,task)
            item=dict(trial=trial,task=task.name,scene=row['scene_id'],oracle_views=len(frames),
                      allowed_points=len(memory.allowed_points(task)),max_scene_quality=float(pred.qual.max()),**meta)
            results.append(item);print(item,flush=True)
            np.savez_compressed(out/f'trial_{trial:02d}.npz',grid=grid,quality=pred.qual,rot=pred.rot,width=pred.width,
                                points=memory.points,labels=memory.labels,task_origin=origin.as_matrix())
            (out/f'views_{trial:02d}.json').write_text(json.dumps(frames,indent=2)+'\n')
    finally:p.disconnect()
    (out/'summary.json').write_text(json.dumps(results,indent=2)+'\n')


if __name__=='__main__':main()
