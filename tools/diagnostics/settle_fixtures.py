"""Prepare stationary test initial states offline, before any task observation.

Scene generation may use simulator truth. These poses are YAML initial states,
not online perception inputs. Every comparison arm must use the same fixtures.
"""
import argparse
import copy
import json
from pathlib import Path
import tempfile
import numpy as np
import pybullet as p
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[2]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--input', type=Path, default=ROOT/'cfg/contact_regions/github_speedup_fixtures.json')
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--audit', type=Path, required=True)
    args = parser.parse_args()
    original = json.loads(args.input.read_text())
    result = copy.deepcopy(original)
    records = []
    p.connect(p.DIRECT)
    with tempfile.TemporaryDirectory(prefix='grasp-fixture-') as temp:
        screen = Path(temp)/'model.urdf'
        screen.write_text(original['occluder_urdf'])
        for name, scene in result['scenes'].items():
            p.resetSimulation()
            p.setPhysicsEngineParameter(fixedTimeStep=1/60, numSubSteps=4)
            p.setGravity(0., 0., -9.81)
            center = np.asarray(scene['center'])
            p.loadURDF(str(ROOT/'assets/plane/model.urdf'), center, globalScaling=.3)
            uids, initial = [], []
            for obj in scene['objects']:
                path = screen if obj['object_id']=='@occluder' else ROOT/obj['object_id']/'model.urdf'
                xyz = center+np.asarray(obj['xyz'])
                quat = Rotation.from_euler('xyz', obj['rpy'], degrees=True).as_quat()
                uid = p.loadURDF(str(path), xyz, quat, globalScaling=obj.get('scale', 1.))
                uids.append(uid)
                initial.append([xyz.tolist(), quat.tolist()])
            stable_frames = 0
            for step in range(1200):
                p.stepSimulation()
                velocities = [p.getBaseVelocity(uid) for uid in uids]
                quiet = all(np.linalg.norm(v)<.001 and np.linalg.norm(w)<.01 for v,w in velocities)
                stable_frames = stable_frames+1 if quiet else 0
                if stable_frames >= 60:
                    break
            if stable_frames < 60:
                raise RuntimeError(f'{name}: did not settle within 20 simulated seconds')
            settled = [p.getBasePositionAndOrientation(uid) for uid in uids]
            for obj, (xyz, quat) in zip(scene['objects'], settled):
                obj['xyz'] = (np.asarray(xyz)-center).tolist()
                obj['rpy'] = Rotation.from_quat(quat).as_euler('xyz', degrees=True).tolist()
            # Recreate from exactly the serialized state, at zero velocity.
            for uid, (xyz, quat) in zip(uids, settled):
                p.resetBasePositionAndOrientation(uid, xyz, quat)
                p.resetBaseVelocity(uid, [0,0,0], [0,0,0])
            max_translation, max_rotation = 0., 0.
            for _ in range(180):
                p.stepSimulation()
                for uid, (xyz, quat) in zip(uids, settled):
                    actual_xyz, actual_quat = p.getBasePositionAndOrientation(uid)
                    max_translation = max(max_translation, float(np.linalg.norm(np.asarray(xyz)-actual_xyz)))
                    max_rotation = max(max_rotation, float((Rotation.from_quat(quat).inv()*Rotation.from_quat(actual_quat)).magnitude()))
            if max_translation > .0005 or max_rotation > np.deg2rad(.5):
                raise RuntimeError(f'{name}: recreated fixture still drifts')
            records.append(dict(scene=name, settling_simulated_s=(step+1)/60,
                original_poses=initial, settled_poses=settled,
                recreated_three_second_max_translation_m=max_translation,
                recreated_three_second_max_rotation_deg=float(np.rad2deg(max_rotation))))
            print(name, 'settled', round((step+1)/60, 2), 's', flush=True)
    p.disconnect()
    result['initialization'] = dict(method='Offline passive settling and saved initial poses',
        source_fixture=str(args.input), simulator_information_used_online=False,
        scene_pose_changes_are_not_algorithm_improvements=True)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, ensure_ascii=False, indent=2)+'\n')
    args.audit.parent.mkdir(parents=True, exist_ok=True)
    args.audit.write_text(json.dumps(records, indent=2)+'\n')


if __name__=='__main__':
    main()
