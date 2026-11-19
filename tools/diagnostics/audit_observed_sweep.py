"""Replay measured TSDF surfaces against frozen grasp candidates, offline."""
import argparse
import json
from pathlib import Path
import time
import numpy as np
from active_grasp.expanded_map import RobotSelfMask
from active_grasp.observed_sweep_cost import ObservedHandSweepCost
from active_grasp.graspgen_geometry import to_vgn_pose
from robot_helpers.perception import CameraIntrinsic
from robot_helpers.spatial import Transform
from vgn.perception import UniformTSDFVolume

ROOT = Path(__file__).resolve().parents[2]


def reconstruct(row, observations, frame, self_mask):
    origin = np.r_[np.mean([row['audit']['bbox_min'][:2], row['audit']['bbox_max'][:2]], axis=0)-.3,
                   row['audit']['bbox_min'][2]-.05]
    volume = UniformTSDFVolume(.6, 80)
    fx,fy,cx,cy,width,height = observations['intrinsic']
    intrinsic = CameraIntrinsic(int(width), int(height), fx,fy,cx,cy)
    v,u = np.indices((int(height), int(width)))
    rays = np.stack([(u-cx)/fx, (v-cy)/fy, np.ones_like(u)], axis=-1)
    # Online filtering runs before ExpandedMapNBV adds the newest frame.
    for depth, pose, q in zip(observations['depths'][:frame-1],
                              observations['poses'][:frame-1], observations['joints'][:frame-1]):
        points = (rays*depth[...,None]).reshape(-1,3)@pose[:3,:3].T+pose[:3,3]
        valid = (depth.ravel()>0)&np.isfinite(depth.ravel())&(points>=origin).all(axis=1)&(points<=origin+.6).all(axis=1)
        ids = np.flatnonzero(valid)
        valid[ids[self_mask.mask(points[ids], q)]] = False
        masked = np.where(valid.reshape(depth.shape), depth, 0).astype(np.float32)
        volume.integrate(masked, intrinsic, Transform.from_matrix(pose).inv()*Transform.from_translation(origin))
    cloud = np.asarray(volume.get_scene_cloud().points)+origin
    return cloud[cloud[:,2]>.205]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('batch', type=Path)
    parser.add_argument('--trials', nargs='+', type=int, required=True)
    args = parser.parse_args()
    rows = {r['global_trial']:r for r in json.loads((args.batch/'trial_records.json').read_text())}
    mask = RobotSelfMask(ROOT/'assets/franka/panda_arm_hand.urdf')
    model = ObservedHandSweepCost()
    model.warmup()
    results = []
    for trial in args.trials:
        row = rows[trial]
        traces = json.loads((args.batch/f'backend_trace_{trial:02d}.json').read_text())
        trace = traces[-1]
        with np.load(args.batch/f'observations_{trial:02d}.npz') as observation:
            cloud = reconstruct(row, observation, trace['frame'], mask)
        tracks = [t for t in trace['tracks'] if t['compatible'] and t['score']>=.8]
        poses = np.asarray([t['pose'] for t in tracks]).reshape(-1,4,4)
        start = time.perf_counter()
        costs, counts = model.evaluate(cloud, poses)
        elapsed = time.perf_counter()-start
        scored = [dict(id=t['id'], original_priority=t['priority'],
            soft_priority=t['priority']-.2*float(c), cost=float(c), points=int(n),
            stable=t['stable'], score=t['score']) for t,c,n in zip(tracks,costs,counts)]
        chosen = next((v['candidates'][v.get('selected_rank',0)]['pose'] for v in reversed(row['validation_trace']) if v['result']=='ready'), None)
        closest = int(np.argmin([np.linalg.norm(to_vgn_pose(p)-chosen) for p in poses])) if chosen is not None and len(poses) else None
        result = dict(global_trial=trial, observed_scene_points=len(cloud), evaluation_s=elapsed,
            candidate_count=len(poses), chosen=scored[closest] if closest is not None else None,
            best_soft=sorted(scored, key=lambda t:-t['soft_priority'])[:8],
            zero_cost_stable=sum(s['stable'] and s['points']==0 for s in scored),
            interpretation='Frozen-candidate ranking only; IK/path/closed-loop success not evaluated.')
        results.append(result)
        print(json.dumps(result, ensure_ascii=False), flush=True)
    out = args.batch/'analysis';out.mkdir(exist_ok=True)
    (out/'observed_sweep_replay.json').write_text(json.dumps(results, ensure_ascii=False, indent=2)+'\n')


if __name__=='__main__':
    main()
