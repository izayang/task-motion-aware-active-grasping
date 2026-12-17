"""Offline close-ups of recorded contacts; never imported by online policy."""
import argparse
import json
from pathlib import Path
import sys

import imageio.v2 as imageio
import numpy as np
from PIL import Image, ImageDraw, ImageFont
import pybullet as p
import trimesh

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'runtime/occlusion_v2'))
from replay import Replay

FONT = '/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf'
TITLE = ImageFont.truetype(FONT, 25)
TEXT = ImageFont.truetype(FONT, 19)


def camera(world, target, yaw, pitch=-23):
    view = p.computeViewMatrixFromYawPitchRoll(target, .30, yaw, pitch, 0, 2)
    projection = p.computeProjectionMatrixFOV(44, 1., .01, 3.)
    pixels = p.getCameraImage(480, 480, view, projection,
                             renderer=p.ER_TINY_RENDERER)[2]
    return Image.fromarray(np.asarray(pixels, np.uint8).reshape(480, 480, 4)[..., :3]), view, projection


def mark_contacts(image, contacts, view, projection):
    transform = np.asarray(projection).reshape(4, 4, order='F') @ np.asarray(view).reshape(4, 4, order='F')
    draw = ImageDraw.Draw(image)
    for point in contacts:
        clip = transform @ np.r_[point, 1.]
        if clip[3] <= 0:
            continue
        xy = clip[:2] / clip[3]
        x, y = (xy[0] + 1)*240, (1 - xy[1])*240
        draw.ellipse((x-5, y-5, x+5, y+5), fill=(255, 232, 20), outline='black', width=1)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('run', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--trials', type=int, nargs='+', default=[21, 3, 8, 23])
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    rows = {r['global_trial']: r for r in json.loads((args.run/'analysis/records.json').read_text())}
    p.connect(p.DIRECT)
    try:
        for trial in args.trials:
            row = rows[trial]
            frames = [json.loads(s) for s in Path(row['physics_file']).read_text().splitlines()]
            # Six seconds of actual recorded execution, sampled at 10 Hz.
            frames = frames[-360::6]
            world = Replay(row['config'])
            asset = json.loads((ROOT/'data/contact_regions/simulation'/row['object_id']/'asset.json').read_text())
            source = trimesh.load(ROOT/asset['source_obj'], process=False)
            labels = np.load(ROOT/'data/contact_regions/annotations'/f"{row['object_id']}.npz")['face_part_ids']
            center = np.asarray(asset['source_center_m'])
            p.changeVisualShape(world.objects[0], -1, rgbaColor=[0, 0, 0, 0])
            bodies = []
            for part in np.unique(labels):
                mesh = source.submesh([np.flatnonzero(labels == part)], append=True, repair=False)
                vertices = np.asarray(mesh.vertices) - center
                color = [.16, .77, .40, 1] if part in row['allowed_parts'] else [.93, .43, .18, 1]
                visual = p.createVisualShape(p.GEOM_MESH, vertices=vertices.tolist(),
                                            indices=np.asarray(mesh.faces).ravel().tolist(), rgbaColor=color)
                bodies.append(p.createMultiBody(baseMass=0, baseVisualShapeIndex=visual))
            output = args.output / f'trial_{trial:02d}_closeup.mp4'
            with imageio.get_writer(str(output), fps=10, codec='libx264', quality=8,
                                    ffmpeg_params=['-movflags', '+faststart']) as writer:
                for frame in frames:
                    world.apply(frame)
                    pose = frame['objects'][frame['object_uids'].index(frame['target_uid'])]
                    for body in bodies:
                        p.resetBasePositionAndOrientation(body, *pose)
                    contacts = []
                    for c in frame['contacts']:
                        if c['body_a'] == frame['robot_uid'] and c['body_b'] == frame['target_uid'] and c['link_a'] in (9, 10):
                            contacts.append(c['point_b'])
                        elif c['body_b'] == frame['robot_uid'] and c['body_a'] == frame['target_uid'] and c['link_b'] in (9, 10):
                            contacts.append(c['point_a'])
                    canvas = Image.new('RGB', (960, 672), (18, 26, 39))
                    draw = ImageDraw.Draw(canvas)
                    draw.text((14, 8), f"Trial {trial:02d} · {row['part_task_name']} · Last six seconds of contact", font=TITLE, fill='white')
                    draw.text((14, 46), 'Green · Allowed   Orange · Other   Yellow · Measured fingertip contacts', font=TEXT, fill='white')
                    for x, yaw in [(0, 40), (480, 220)]:
                        picture, view, projection = camera(world, pose[0], yaw)
                        mark_contacts(picture, contacts, view, projection)
                        canvas.paste(picture, (x, 80))
                    draw.text((14, 568), row['failure_reason'], font=TITLE, fill=(255, 210, 150))
                    draw.text((14, 606), 'Offline overlay. Yellow points may lie behind the mesh. No new simulation.', font=TEXT, fill='white')
                    draw.text((14, 635), '1× Simulation time at 10 fps. Full-model colors are for review only.', font=TEXT, fill='white')
                    writer.append_data(np.asarray(canvas))
                canvas.save(output.with_suffix('.png'))
            print(output, flush=True)
    finally:
        p.disconnect()


if __name__ == '__main__':
    main()
