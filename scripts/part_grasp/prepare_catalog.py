"""Register all accepted annotated objects, with paired NBV scoring arms.

Only experiment fixtures change: an initially intersecting screen is moved
outward before registration. This geometry check never supplies online input.
"""
import argparse
import hashlib
import json
import subprocess
import sys
import zipfile
from pathlib import Path

import numpy as np
import pybullet as p
import yaml

REPO = Path(__file__).resolve().parents[2]
METHODS = ['gg_contact_support_best_fast_nomap', 'gg_focus_support_best_fast_nomap']


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--repeats', type=int, default=2)
    parser.add_argument('--seed', type=int, default=2026111819)
    args = parser.parse_args()
    out = args.output.resolve()
    catalog = json.loads((REPO / 'data/contact_regions/catalog.json').read_text())['objects']
    objects = [x['object_id'] for x in catalog]
    tasks = list(dict.fromkeys(t['id'] for x in catalog for t in x['tasks']))
    subprocess.run([sys.executable, str(Path(__file__).with_name('prepare_graspgen.py')),
                    '--output', str(out), '--objects', *objects, '--tasks', *tasks,
                    '--yaw', '0', '90', '--occlusion', 'external', '--methods', *METHODS,
                    '--repeats', str(args.repeats), '--seed', str(args.seed),
                    '--finger-contact-guard'], check=True)
    plan = json.loads((out / 'experiment_plan.json').read_text())
    audit = []
    p.connect(p.DIRECT)
    try:
        for name in dict.fromkeys(r['config'] for r in plan['trials']):
            path = Path(name)
            scene = yaml.safe_load(path.read_text())
            p.resetSimulation()
            ids = []
            for obj in scene['objects']:
                ids.append(p.loadURDF(str(Path(obj['object_id']) / 'model.urdf'),
                    basePosition=(np.asarray(scene['center']) + obj['xyz']).tolist(),
                    baseOrientation=p.getQuaternionFromEuler(np.deg2rad(obj['rpy']).tolist()),
                    globalScaling=obj.get('scale', 1.), useFixedBase=True))
            before = float(scene['objects'][1]['xyz'][0])
            steps = 0
            while p.getClosestPoints(ids[0], ids[1], distance=.005):
                scene['objects'][1]['xyz'][0] -= .01
                p.resetBasePositionAndOrientation(ids[1],
                    (np.asarray(scene['center']) + scene['objects'][1]['xyz']).tolist(), [0,0,0,1])
                steps += 1
                if steps > 30:
                    raise RuntimeError('Could not create non-intersecting fixture: ' + name)
            if steps:
                path.write_text(yaml.safe_dump(scene))
            audit.append(dict(config=path.name, screen_x_before=before,
                              screen_x_after=scene['objects'][1]['xyz'][0],
                              collision_clearance_at_initial_pose_m=.005,
                              setup_only=True, not_an_online_collision_prior=True))
    finally:
        p.disconnect()
    expected = sum(len(x['tasks']) for x in catalog) * 2 * args.repeats * len(METHODS)
    assert len(plan['trials']) == expected
    plan['scope'] = f"All {len(objects)} active objects and {sum(len(x['tasks']) for x in catalog)} part tasks; paired scoring comparison on identical accelerated backend. Fixed yaw fixtures, not broad scene generalization."
    plan['fixture_notes'] = 'Screen geometry is used offline only to avoid initial object intersection; moved outward in 1 cm steps only when 5 mm separation is absent. See scene_setup_audit.json. All methods use each resulting fixture identically.'
    (out / 'experiment_plan.json').write_text(json.dumps(plan, ensure_ascii=False, indent=2) + '\n')
    (out / 'scene_setup_audit.json').write_text(json.dumps(audit, indent=2) + '\n')
    metric = json.loads((out / 'evaluation_protocol.json').read_text())
    metric['scope'] = plan['scope']
    (out / 'evaluation_protocol.json').write_text(json.dumps(metric, ensure_ascii=False, indent=2) + '\n')
    coverage = [dict(object=x['object_id'], name=x['name'], task=t['id'], allowed_parts=t['allowed_parts'],
                     trials_per_method=2*args.repeats) for x in catalog for t in x['tasks']]
    (out / 'catalog_coverage.json').write_text(json.dumps(coverage, ensure_ascii=False, indent=2) + '\n')
    protocol = json.loads((out / 'protocol.json').read_text())
    for name in protocol['source_sha256']:
        protocol['source_sha256'][name] = digest(REPO / name)
    for file in ['scene_setup_audit.json', 'catalog_coverage.json']:
        protocol['source_sha256'][str((out / file).relative_to(REPO))] = digest(out / file)
    protocol['plan_sha256'] = digest(out / 'experiment_plan.json')
    protocol['evaluation_protocol_sha256'] = digest(out / 'evaluation_protocol.json')
    protocol['development_commit'] = subprocess.check_output(['git','rev-parse','HEAD'], cwd=REPO, text=True).strip()
    (out / 'protocol.json').write_text(json.dumps(protocol, indent=2) + '\n')
    with zipfile.ZipFile(out / 'registered_source.zip', 'w', zipfile.ZIP_DEFLATED) as archive:
        for name in protocol['source_sha256']:
            archive.write(REPO / name, name)
    print('Registered', len(objects), 'objects,', len(coverage), 'tasks,', expected, 'trials', flush=True)
    print('Moved screens:', [(x['config'], x['screen_x_after']) for x in audit if x['screen_x_after'] != x['screen_x_before']])


if __name__ == '__main__':
    main()
