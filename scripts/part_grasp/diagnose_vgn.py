"""Offline re-run of saved observations; isolates smoothing and part filtering.

No complete mesh, hidden labels or object pose is used. The saved target ROI
is the same declared prior supplied in the original online trial.
"""
import argparse
import json
import sys
from pathlib import Path
from types import SimpleNamespace

import numpy as np
from scipy import ndimage
import torch
import active_grasp
from robot_helpers.spatial import Transform
from vgn.detection import Output, VGN, select_local_maxima
from vgn.perception import UniformTSDFVolume

ROOT = Path(__file__).resolve().parents[2]
active_grasp.__path__.append(str(ROOT / 'src/active_grasp'))
from active_grasp.part_task import ObservedPartMap, PartTask, prediction_contacts
from active_grasp.vgn_augmentation import rotate_grid, restore_prediction


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('run', type=Path)
    parser.add_argument('--trials', nargs='+', type=int, required=True)
    parser.add_argument('--sigmas', nargs='+', type=float, default=[1., .5, 0.])
    parser.add_argument('--turns', nargs='+', type=int, default=[0])
    args = parser.parse_args()
    base = args.run.resolve()
    outdir = base / ('analysis/vgn_replay' if args.turns == [0] else 'analysis/vgn_rotation_replay')
    outdir.mkdir(exist_ok=True)
    rows = {r['global_trial']: r for r in json.loads((base / 'trial_records.json').read_text())}
    vgn = VGN(ROOT / 'third_party/vgn/assets/models/vgn_conv.pth')
    print('Inference device:', vgn.device, flush=True)
    summary = []
    for trial in args.trials:
        row = rows[trial]
        saved = np.load(base / f'observations_{trial:02d}.npz')
        fx, fy, cx, cy, w, h = saved['intrinsic']
        intrinsic = SimpleNamespace(fx=fx, fy=fy, cx=cx, cy=cy, width=int(w), height=int(h))
        bbox_min, bbox_max = np.asarray(row['audit']['bbox_min']), np.asarray(row['audit']['bbox_max'])
        origin = Transform.from_translation(np.r_[(bbox_min[:2] + bbox_max[:2])/2 - .15, bbox_min[2] - .05])
        volume = UniformTSDFVolume(.3, 40)
        memory = ObservedPartMap()
        task = PartTask(row['part_task'], tuple(row['allowed_parts']))
        history = {(sigma,k): np.zeros((12, 40, 40, 40), np.float32) for sigma in args.sigmas for k in args.turns}
        records = []
        for index, (depth, pose, labels) in enumerate(zip(saved['depths'], saved['poses'], saved['labels'])):
            camera = Transform.from_matrix(pose)
            volume.integrate(depth, intrinsic, camera.inv() * origin)
            memory.integrate(depth, labels, pose, intrinsic)
            grid = volume.get_grid()
            with torch.no_grad():
                grids = np.stack([rotate_grid(grid, k) for k in args.turns])[:,None]
                qs, rots, widths = vgn.net(torch.from_numpy(grids).to(vgn.device))
            for ki, k in enumerate(args.turns):
              raw_q = qs[ki,0].cpu().numpy()
              r, width = rots[ki].cpu().numpy(), widths[ki,0].cpu().numpy()
              rotated = grids[ki,0]
              valid = ndimage.binary_dilation(rotated > .5, iterations=2, mask=~((rotated > 1e-3) & (rotated < .5)))
              for sigma in args.sigmas:
                quality = ndimage.gaussian_filter(raw_q, sigma, mode='nearest')
                quality[~valid] = 0
                pred = restore_prediction(Output(quality, r, width), k)
                mask, evidence = prediction_contacts(pred, volume.voxel_size, origin.as_matrix(), memory, task)
                filtered = Output(np.where(mask, pred.qual, 0), pred.rot, pred.width)
                grasps, qualities = select_local_maxima(volume.voxel_size, filtered, .9)
                history[sigma,k][index % 12] = filtered.qual
                in_bbox = []
                stable = []
                for grasp, quality_value in zip(grasps, qualities):
                    tip = (origin * grasp.pose).apply([0, 0, .05])
                    if np.all((tip >= bbox_min) & (tip <= bbox_max)):
                        in_bbox.append(float(quality_value))
                        ijk = tuple(np.rint(grasp.pose.translation / volume.voxel_size).astype(int))
                        past = history[sigma,k][(slice(None),) + ijk]
                        if np.count_nonzero(past) == 12 and past.mean() > .9:
                            stable.append(float(quality_value))
                records.append(dict(frame=index+1, sigma=sigma, quarter_turns=k, visible_allowed_pixels=int(np.isin(labels, task.allowed_parts).sum()),
                    accumulated_allowed_points=len(memory.allowed_points(task)), raw_max_quality=float(raw_q.max()),
                    max_scene_quality=float(pred.qual.max()), part_filter=evidence,
                    part_local_maxima=len(grasps), inside_target_candidates=len(in_bbox), stable_before_ik=len(stable)))
        raw_restored = restore_prediction(Output(raw_q, r, width), k)
        np.savez_compressed(outdir / f'trial_{trial:02d}_last.npz', tsdf=grid, raw_quality=raw_restored.qual,
                            rotations=raw_restored.rot, widths=raw_restored.width,
                            prediction_quarter_turns=k, prediction_frame='original_task_frame',
                            observed_points=memory.points, observed_labels=memory.labels,
                            task_origin=origin.as_matrix())
        (outdir / f'trial_{trial:02d}.json').write_text(json.dumps(records, indent=2)+'\n')
        for sigma in args.sigmas:
          for k in args.turns:
            rs = [r for r in records if r['sigma'] == sigma and r['quarter_turns']==k]
            item = dict(trial=trial, scene=row['scene_id'], task=task.name, sigma=sigma, quarter_turns=k,
                        max_part_quality=max((r['part_filter'].get('max_compatible_quality') or 0) for r in rs),
                        max_local_maxima=max(r['part_local_maxima'] for r in rs),
                        max_inside_target=max(r['inside_target_candidates'] for r in rs),
                        first_stable_before_ik=next((r['frame'] for r in rs if r['stable_before_ik']), None))
            summary.append(item)
            print(item, flush=True)
    (outdir / 'summary.json').write_text(json.dumps(summary, indent=2)+'\n')


if __name__ == '__main__':
    main()
