"""Offline backend probe on recorded VISIBLE target surfaces, never hidden mesh.

This is a candidate-generation diagnosis, not a closed-loop success benchmark.
The task label is deliberately not used to crop away the rest of the object.
"""
import argparse
import json
from pathlib import Path
import sys
import time

import numpy as np
import torch

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/'third_party/GraspGen'))
from grasp_gen.grasp_server import GraspGenSampler, load_grasp_cfg


def main():
    p = argparse.ArgumentParser()
    p.add_argument('run', type=Path)
    p.add_argument('--trials', nargs='+', type=int, default=[1, 5, 11, 12])
    p.add_argument('--seeds', nargs='+', type=int, default=[0, 1, 2])
    p.add_argument('--num-grasps', type=int, default=200)
    p.add_argument('--proposal-source', choices=['diffusion', 'part_obb'], default='diffusion')
    args = p.parse_args()
    base = args.run.resolve()
    outdir = base/('analysis/graspgen_replay' if args.proposal_source == 'diffusion'
                  else 'analysis/graspgen_part_obb_replay')
    outdir.mkdir(exist_ok=True)
    cfg = load_grasp_cfg(str(ROOT/'data/graspgen/checkpoints/graspgen_franka_panda.yml'))
    cfg.discriminator.checkpoint_object_encoder_pretrained = cfg.eval.checkpoint
    model = GraspGenSampler(cfg)
    trials = {r['global_trial']: r for r in json.loads((base/'trial_records.json').read_text())}
    rows = []
    for trial in args.trials:
        source = base/f'analysis/vgn_replay/trial_{trial:02d}_last.npz'
        saved = np.load(source)
        observed_points = saved['observed_points'].astype(np.float32)
        for seed in args.seeds:
            np.random.seed(seed)
            torch.manual_seed(seed)
            torch.cuda.manual_seed_all(seed)
            # Official training/demo use 2048 points. Preserve whole-object
            # context and record the sampled indices for exact input auditing.
            ids = np.random.choice(len(observed_points), 2048,
                                   replace=len(observed_points) < 2048)
            points = observed_points[ids]
            torch.cuda.synchronize()
            start = time.perf_counter()
            if args.proposal_source == 'diffusion':
                grasps, scores = GraspGenSampler.run_inference(
                    points, model, num_grasps=args.num_grasps,
                    grasp_threshold=-1., topk_num_grasps=args.num_grasps,
                    min_grasps=1, max_tries=1, remove_outliers=False)
            else:
                # Task-conditioned adaptation of the official GraspMoE OBB
                # branch. Only proposal locations use observed allowed parts;
                # discriminator sees the SAME whole-object cloud as diffusion.
                from grasp_gen.samplers.graspmoe import _run_obb_branch
                allowed = observed_points[np.isin(saved['observed_labels'],trials[trial]['allowed_parts'])]
                center = points.mean(axis=0)
                grasps, scores, _, _ = _run_obb_branch(
                    allowed, torch.from_numpy(points-center).cuda(), center,
                    model, num_yaws=36, z_offsets_cm=(-4,-3,-2,-1,0),
                    obb_mode='pca', gripper_width_m=.08, gripper_depth_m=.10527314,
                    skip_obb_rule='auto', obb_density='dense-topandside',
                    obb_position_spacing_m=.01)
                grasps, scores = torch.from_numpy(grasps), torch.from_numpy(scores)
            torch.cuda.synchronize()
            elapsed = time.perf_counter()-start
            grasps, scores = grasps.cpu().numpy(), scores.cpu().numpy()
            filename = f'trial_{trial:02d}_seed_{seed}.npz'
            np.savez_compressed(outdir/filename, grasps=grasps, scores=scores,
                points=observed_points, labels=saved['observed_labels'], sampled_indices=ids)
            row = dict(trial=trial, seed=seed, input_points=len(observed_points),
                sampled_points=len(points), generated=len(grasps),
                scores_above_08=int((scores>=.8).sum()), max_score=float(scores.max()),
                inference_seconds=elapsed, file=filename,
                source=str(source), hidden_geometry_used=False,
                proposal_source=args.proposal_source, outlier_removal=False,
                gripper_convention='GraspGen: closing X, approach +Z, hand base origin')
            rows.append(row)
            print(json.dumps(row), flush=True)
            (outdir/'summary.json').write_text(json.dumps(rows,indent=2)+'\n')


if __name__ == '__main__':
    main()
