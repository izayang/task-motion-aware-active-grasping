"""Replay actual recorded physics with the algorithm's latest part-labelled depth.

The label panel uses saved sensor input, never a complete model rendered as if
the algorithm had observed it. Offline contact audit supplies the outcome.
"""
import argparse
import hashlib
import json
import subprocess
import sys
from pathlib import Path

import imageio.v2 as imageio
import numpy as np
import pybullet as p
from PIL import Image, ImageDraw, ImageFont

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'runtime/occlusion_v2'))
from replay import Replay

FONT = '/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf'
TITLE = ImageFont.truetype(FONT, 23)
NORMAL = ImageFont.truetype(FONT, 17)
SMALL = ImageFont.truetype(FONT, 14)
METHODS = {'part_nbv': 'Part weighted NBV', 'part_geometry': 'Geometry NBV with part constraints'}


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def label_panel(depth, labels, allowed):
    gray = np.clip((1 - depth / 1.0) * 180, 0, 180).astype(np.uint8)
    color = np.repeat(gray[..., None], 3, axis=2)
    color[labels > 0] = [225, 151, 61]
    color[np.isin(labels, allowed)] = [40, 215, 124]
    return Image.fromarray(color)


def render(row, dest, base):
    source = Path(row['source_state_file'])
    assert sha(source) == row['state_sha256']
    frames = [json.loads(line) for line in source.read_text().splitlines()]
    physics = [json.loads(line) for line in Path(row['physics_file']).read_text().splitlines()]
    state_at = {f['step']: f for f in physics}
    observed = np.load(base / f"observations_{row['global_trial']:02d}.npz")
    world = Replay(row['config'])
    thumbnails = []
    current_obs = -1
    with imageio.get_writer(str(dest), fps=10, codec='libx264', quality=7,
                            ffmpeg_params=['-movflags', '+faststart']) as writer:
        for index, frame in enumerate(frames):
            world.apply(frame)
            detail = state_at.get(frame['step'], {})
            epoch = detail.get('epoch_s', frame.get('epoch_s', 0))
            current_obs = int(np.searchsorted(observed['epochs'], epoch, side='right') - 1)
            canvas = Image.new('RGB', (960, 720), (19, 27, 39))
            draw = ImageDraw.Draw(canvas)
            draw.text((12, 3), f"{row['object_name']} · {row['part_task_name']} | Any direction", font=TITLE, fill='white')
            draw.text((12, 36), METHODS[row['method']] + ' | Visible labels and past observations', font=NORMAL, fill='white')
            draw.text((12, 60), f"Final pickup {'Success' if row['physical_success'] else 'Failure'}, Contact audit {'Pass' if row.get('primary_part_success', row['task_success']) else 'Fail'}"
                      f" | {row['vgn_calls']} frames | Search + execution {row['total_task_s']:.1f}s", font=NORMAL, fill=(200, 222, 240))
            canvas.paste(Image.fromarray(world.external(640, 390, [.34, 0, .40], 1.20)), (0, 92))
            canvas.paste(Image.fromarray(world.external(320, 390, [.50, 0, .26], .45)), (640, 92))
            canvas.paste(Image.fromarray(world.camera.get_image()[0]), (0, 480))
            if current_obs >= 0:
                canvas.paste(label_panel(observed['depths'][current_obs], observed['labels'][current_obs], row['allowed_parts']), (320, 480))
            draw = ImageDraw.Draw(canvas)
            for x, label in [(8, 'Wrist camera replay'), (328, 'Latest sensor input')]:
                draw.rectangle((x - 4, 482, x + 178, 506), fill=(19, 27, 39))
                draw.text((x, 484), label, font=SMALL, fill='white')
            draw.text((652, 494), 'Green · Allowed', font=SMALL, fill=(40, 215, 124))
            draw.text((652, 520), 'Orange · Other parts', font=SMALL, fill=(225, 151, 61))
            draw.text((652, 546), 'Gray · Measured depth', font=SMALL, fill='white')
            draw.text((652, 581), f"Latest fused frame {max(current_obs + 1, 0)} / {row['vgn_calls']}", font=SMALL, fill='white')
            draw.text((652, 608), f"Simulation time {frame['step']/60:.1f}s, Lift {frame['target_lift_m']*100:.1f}cm", font=SMALL, fill='white')
            draw.text((652, 635), str(detail.get('phase', 'initialization')), font=SMALL, fill='white')
            draw.text((652, 677), 'Recorded states at 1× simulation speed', font=SMALL, fill=(200, 222, 240))
            draw.text((652, 699), 'Physics enabled · Recorded states', font=SMALL, fill=(200, 222, 240))
            writer.append_data(np.asarray(canvas))
            if index in (0, len(frames) // 2, len(frames) - 1):
                thumbnails.append(canvas.copy())
    return thumbnails


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('run', type=Path)
    parser.add_argument('--trials', type=int, nargs='+', required=True)
    args = parser.parse_args()
    base = args.run.resolve()
    out = base / 'videos'
    out.mkdir(exist_ok=True)
    rows = {r['global_trial']: r for r in json.loads((base / 'analysis/records.json').read_text())}
    manifest = []
    p.connect(p.DIRECT)
    try:
        for trial in args.trials:
            row = rows[trial]
            dest = out / f'trial_{trial:02d}.mp4'
            thumbs = render(row, dest, base)
            subprocess.run(['ffmpeg', '-v', 'error', '-i', str(dest), '-f', 'null', '-'], check=True)
            sheet = Image.new('RGB', (960, 720 * len(thumbs)))
            for i, thumb in enumerate(thumbs):
                sheet.paste(thumb, (0, 720 * i))
            sheet.save(dest.with_suffix('.jpg'))
            manifest.append(dict(trial=trial, video=str(dest), sha256=sha(dest),
                                 source=str(row['source_state_file']), source_sha256=row['state_sha256'],
                                 sensor_source=str(base / f'observations_{trial:02d}.npz'),
                                 selection='Development demonstration; successes and failures retained in report.',
                                 physical_success=row['physical_success'], task_success=row['task_success'],
                                 decode_verified=True, playback='1x simulation time; measured wall time labelled separately'))
            print('Rendered', dest, flush=True)
    finally:
        p.disconnect()
    (out / 'manifest.json').write_text(json.dumps(manifest, ensure_ascii=False, indent=2) + '\n')


if __name__ == '__main__':
    main()
