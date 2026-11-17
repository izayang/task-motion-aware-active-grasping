"""Plot a saved depth/corridor example; no simulator or hidden geometry."""
import argparse
import itertools
import json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle

ROOT = Path(__file__).resolve().parents[2]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('run', type=Path)
    parser.add_argument('--trial', type=int, default=15)
    args = parser.parse_args()
    run = args.run.resolve()
    row = next(r for r in json.loads((run/'trial_records.json').read_text()) if r['global_trial']==args.trial)
    event = next(v for v in row['validation_trace'] if v.get('unknown_points'))
    f = event['frame']
    with np.load(run/f'observations_{args.trial:02d}.npz') as data:
        depth = data['depths'][f-1].copy()
        pose = data['poses'][f-1].copy()
        fx, fy, cx, cy, w, h = data['intrinsic']
    points = np.asarray(event['unknown_points'])
    local = (points-pose[:3, 3]) @ pose[:3, :3]
    uv = local[:, :2] / np.maximum(local[:, 2, None], 1e-9) * [fx, fy] + [cx, cy]
    in_image = (local[:, 2]>.02) & (uv[:, 0]>=0) & (uv[:, 0]<w) & (uv[:, 1]>=0) & (uv[:, 1]<h)
    v, u = np.indices(depth.shape)
    camera_points = np.stack([(u-cx)/fx*depth, (v-cy)/fy*depth, depth], axis=-1).reshape(-1, 3)
    cloud = camera_points @ pose[:3, :3].T + pose[:3, 3]
    keep = np.isfinite(depth.ravel()) & (depth.ravel() > 0) & (depth.ravel()<.99)
    keep &= (cloud[:, 0]>.1)&(cloud[:, 0]<.9)&(abs(cloud[:, 1])<.45)&(cloud[:, 2]>.15)&(cloud[:, 2]<.85)
    cloud = cloud[keep][::4]
    lo, hi = np.array(row['audit']['bbox_min']), np.array(row['audit']['bbox_max'])

    fig = plt.figure(figsize=(14, 8), layout='constrained')
    grid = fig.add_gridspec(2, 2, height_ratios=[3.3, 1.4])
    ax = fig.add_subplot(grid[0, 0])
    ax.imshow(depth, cmap='viridis', vmin=.2, vmax=1.)
    ax.set_title(f'Actual wrist depth image, frame {f}\nUnknown corridor samples in this image: {in_image.sum()} / {len(points)}')
    ax.set_xlabel('Image column'); ax.set_ylabel('Image row')
    ax.text(.02, .03, 'Dark = nearer surface; light = farther / no hit', transform=ax.transAxes,
            bbox=dict(facecolor='white', alpha=.9, edgecolor='none'), fontsize=9)

    ax = fig.add_subplot(grid[0, 1])
    ax.scatter(cloud[:, 0], cloud[:, 2], s=2, color='#929fa6', alpha=.45, label='Depth surface (current frame)')
    ax.scatter(points[:, 0], points[:, 2], s=10, color='#db6139', label='Unconfirmed arm-path samples')
    ax.add_patch(Rectangle((lo[0], lo[2]), hi[0]-lo[0], hi[2]-lo[2], fill=False, lw=2, ec='#158071', label='Target bounding box'))
    cam = pose[:3, 3]
    corners = np.array([[(px-cx)/fx*.65, (py-cy)/fy*.65, .65] for px, py in itertools.product([0,w], [0,h])])
    world = corners@pose[:3, :3].T+cam
    for i, tip in enumerate(world):
        ax.plot([cam[0], tip[0]], [cam[2], tip[2]], color='#4677b5', lw=1, alpha=.65,
                label='Camera frustum edges (projection)' if i==0 else None)
    ax.scatter([cam[0]], [cam[2]], color='#245ca5', marker='D', s=65, label='Wrist camera')
    ax.set(xlim=(.1,.9), ylim=(.15,.85), xlabel='World x (m)', ylabel='Height z (m)',
           title='Side projection: missing samples are above the object')
    ax.set_aspect('equal'); ax.legend(loc='lower left', fontsize=8)

    ax = fig.add_subplot(grid[1, :])
    obs=row['observation_trace']; frames=[o['frame'] for o in obs]
    ax.scatter(frames, [1]*len(obs), c=['#158071' if o['stable'] else '#b8c0c6' for o in obs], marker='s', s=65)
    wait=[o['frame'] for o in obs if o['stable'] and o['validation_eligible'] and o['frame']>=o['feedback_cooldown_until']
          and o['frame'] not in {e['frame'] for e in row['validation_trace']}]
    ax.scatter(wait, [.55]*len(wait), color='#db6139', marker='s', s=65)
    for e in row['validation_trace']:
        ef=e['frame']; ready=e['result']=='ready'
        label='Passed full check' if ready else f"Corridor evidence: {e.get('best_free_fraction', 0):.1%}"
        ax.axvline(ef, color='#434c54', lw=1, ls=':')
        ax.annotate(f'Frame {ef}\n{label}', xy=(ef,1.1), xytext=(ef,1.35), ha='center', fontsize=10)
    ax.set(xlim=(0,len(obs)+3), ylim=(.25,1.95), yticks=[.55,1],
           yticklabels=['Waiting for camera arrival*', 'Stable task grasp exists'], xlabel='Integrated depth frame')
    ax.text(.01,.95,'Green: stable grasp candidate. Orange: eligible for recheck, but recovery motion still running.',
            transform=ax.transAxes, va='top', fontsize=10)
    ax.grid(axis='x', alpha=.15)
    fig.suptitle(f'Why observation continued — trial {args.trial}, {row["task"]} approach, {row["band"]} occlusion', fontsize=16)
    fig.supxlabel('* Eligible for recheck does not mean a collision-free, executable grasp was already available.', fontsize=10)
    dest=run/'analysis'/f'reobservation_trial_{args.trial:02d}'
    fig.savefig(dest.with_suffix('.png'), dpi=150)
    fig.savefig(dest.with_suffix('.pdf'))
    print(dest.with_suffix('.png'))


if __name__=='__main__':main()
