"""OFFLINE visibility audit: remove only external occluders for the denominator.

No counterfactual geometry or labels are sent to any online policy. The
denominator is the same camera, target pose and robot, without other objects;
it is not the complete surface area of the requested part.
"""
import argparse
import json
import sys
from pathlib import Path

import numpy as np
import pybullet as p
import yaml
from robot_helpers.spatial import Transform

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'runtime/occlusion_v2'))
from replay import Replay
from visible_sensor import VisiblePartRenderer


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('run', type=Path)
    args = parser.parse_args()
    base = args.run.resolve()
    rows = json.loads((base / 'trial_records.json').read_text())
    states = json.loads((base / 'state_recordings.json').read_text())
    results = []
    p.connect(p.DIRECT)
    try:
        for row in rows:
            trial = row['global_trial']
            record = next(s for s in states if s['trial'] == trial - 1)
            observed = np.load(base / f'observations_{trial:02d}.npz')
            physics = [json.loads(line) for line in (base / record['physics_file']).read_text().splitlines()]
            # Reset precedes the first observation by about two seconds. In
            # particular, a rolling screwdriver must not be evaluated at its
            # reset pose with a later camera image. Use the recorded state at
            # the first integration; sensor/exposure latency remains explicit.
            first = min(physics, key=lambda f: abs(f['epoch_s'] - observed['epochs'][0]))
            camera_pose = Transform.from_matrix(observed['poses'][0])
            world = Replay(row['config'])
            world.apply(first)
            config = yaml.safe_load(Path(row['config']).read_text())
            sensor = VisiblePartRenderer(config['objects'][0]['object_id'], world.objects[0])

            _, depth, mask = world.camera.get_image(camera_pose)
            actual = sensor.label_visible(depth, mask, camera_pose, world.camera.intrinsic)
            for uid in world.objects[1:]:
                p.resetBasePositionAndOrientation(uid, [10 + uid, 10, 10], [0, 0, 0, 1])
            _, depth_ref, mask_ref = world.camera.get_image(camera_pose)
            reference = sensor.label_visible(depth_ref, mask_ref, camera_pose, world.camera.intrinsic)
            allowed = row['allowed_parts']
            n_actual = int(np.isin(actual, allowed).sum())
            n_reference = int(np.isin(reference, allowed).sum())
            total_actual = int((mask == world.objects[0]).sum())
            total_reference = int((mask_ref == world.objects[0]).sum())
            result = dict(
                trial=trial, scene=row['scene_id'], part_task=row['part_task'],
                observed_first_allowed_pixels=int(np.isin(observed['labels'][0], allowed).sum()),
                reference_state_epoch_s=first['epoch_s'],
                first_integration_epoch_s=float(observed['epochs'][0]),
                reference_timing='Nearest 60 Hz physics sample to first integration; exact exposure-to-integration latency was not archived in this batch.',
                replay_initial_allowed_pixels=n_actual,
                no_external_occluder_allowed_pixels=n_reference,
                initial_external_occlusion_of_part=(1 - n_actual / n_reference) if n_reference else None,
                initial_external_occlusion_of_target=(1 - total_actual / total_reference) if total_reference else None,
                replay_initial_target_pixels=total_actual,
                no_external_occluder_target_pixels=total_reference,
                maximum_observed_allowed_pixels=int(np.isin(observed['labels'], allowed).sum(axis=(1, 2)).max()),
                interpretation='Counterfactual same-camera external occlusion only; self-occluded faces are absent from both numerator and denominator. For moving targets the reference is approximate because integration follows exposure.',
            )
            results.append(result)
            print(trial, row['part_task'], n_actual, '/', n_reference,
                  'external part occlusion', result['initial_external_occlusion_of_part'], flush=True)
    finally:
        p.disconnect()
    (base / 'analysis').mkdir(exist_ok=True)
    (base / 'analysis/visibility.json').write_text(json.dumps(results, ensure_ascii=False, indent=2) + '\n')


if __name__ == '__main__':
    main()
