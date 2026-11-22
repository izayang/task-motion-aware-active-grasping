"""Replay the visible RGB-D history and audit first physical contacts in G1/T1."""
import argparse
import csv
import json
from collections import Counter
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import yaml
from scipy.spatial import cKDTree

from active_grasp.expanded_map import RobotSelfMask, fuse_world_depth, support_measurement_mask
from robot_helpers.spatial import Transform
from vgn.perception import UniformTSDFVolume

ROOT = Path(__file__).resolve().parents[2]
ROBOT_URDF = ROOT/'assets/franka/panda_arm_hand.urdf'
LINKS = ['panda_link' + str(n) for n in range(1, 9)] + [
    'panda_hand', 'panda_leftfinger', 'panda_rightfinger', 'camera_depth_optical_frame']
SURFACE_RADIUS_M = .015


def robot_contact(frame, require_legal_phase=False, terminal_start=None):
    for contact in frame['contacts']:
        for side, other in (('a', 'b'), ('b', 'a')):
            if contact['body_' + side] != frame['robot_uid']:
                continue
            body = contact['body_' + other]
            link = contact['link_' + side]
            target_permission = frame['phase'] == 'grasp_execution' and (
                not require_legal_phase or terminal_start is not None
                and frame['epoch_s'] >= terminal_start)
            if target_permission and body == frame['target_uid'] and link in (9, 10):
                continue
            if body == frame['support_uid'] or body in frame['object_uids']:
                yield body, link, contact['point_' + other]


def selected_validation(row):
    for event in reversed(row['validation_trace']):
        if event['result'] == 'ready':
            chosen = next(candidate for candidate in event['candidates']
                          if candidate['rank'] == event['selected_rank'])
            return event, chosen
    return {}, {}


def stage_at(moment, events):
    for stage in ('retreat', 'closure', 'approach_terminal', 'approach', 'pregrasp'):
        start = events.get(stage + '_start')
        if start is not None and start <= moment:
            return stage if moment <= events.get(stage + '_end', float('inf')) else stage + '_settle'
    return 'before_motion'


def visibility(file, count, origin, mask, roi, kind, support_z):
    volume = UniformTSDFVolume(.6, 80)
    with np.load(file) as saved:
        fx, fy, cx, cy, w, h = saved['intrinsic']
        intrinsic = SimpleNamespace(fx=fx, fy=fy, cx=cx, cy=cy, width=int(w), height=int(h))
        v, u = np.indices((int(h), int(w)))
        rays = np.stack([(u-cx)/fx, (v-cy)/fy, np.ones_like(u)], axis=-1)
        arrays = [saved[k] for k in ('depths', 'poses', 'joints')]
        if not 0 < count <= len(arrays[0]):
            raise ValueError(f'Invalid planning frame {count} in {file}')
        direct = []
        for depth, pose, q in zip(*(a[:count] for a in arrays), strict=True):
            points, _ = fuse_world_depth(volume, origin, rays, depth, Transform.from_matrix(pose),
                                        q, intrinsic, mask)
            if kind == 'table':
                keep = support_measurement_mask(depth, points, support_z)
                keep &= np.linalg.norm(points-roi, axis=1) <= 2*SURFACE_RADIUS_M
                nearby = points[keep]
                direct.extend(nearby[~mask.mask(nearby, q)])
    cloud = np.asarray(volume.get_scene_cloud().points) + origin
    if kind == 'table':
        cloud = cloud[np.abs(cloud[:, 2]-support_z) <= .0075]
    return cloud, np.asarray(direct).reshape((-1, 3))


def entry_state(samples, hulls, mask, link, points):
    """First sampled robot hull containing a point, in trajectory/frame order."""
    bounds = [(offset, lo, hi, eq) for name, offset, lo, hi, eq in hulls if name == link]
    if not bounds or not len(points):
        return None
    for index, sample in enumerate(samples):
        tf = mask.transforms(sample['q'])[link]
        for offset, lo, hi, eq in bounds:
            m = tf @ offset
            local = (points-m[:3, 3]) @ m[:3, :3]
            local = local[np.logical_and(local >= lo, local <= hi).all(axis=1)]
            if len(local) and np.any((local @ eq[:, :3].T + eq[:, 3] <= 1e-9).all(axis=1)):
                return dict(index=index, stage=sample['stage'], epoch_s=sample.get('epoch_s'))
    return None


def audit(row, summary, run, recording, mask):
    events = {e['stage']: e['epoch_s'] for e in row['executor'].get('execution_events', [])}
    event, candidate = selected_validation(row)
    phase = None
    first = None
    actual = []
    with (run/recording['physics_file']).open() as stream:
        for line in stream:
            frame = json.loads(line)
            if frame['phase'] != 'grasp_execution':
                continue
            stage = stage_at(frame['epoch_s'], events)
            if stage in ('pregrasp', 'approach'):
                actual.append(dict(stage=stage, q=frame['joints'][:7], epoch_s=frame['epoch_s']))
            hits = list(robot_contact(frame))
            if hits:
                first, phase = (frame, hits[0]), stage
                break
    clean = summary['part_success'] == 'True' and all(
        summary[key] == 'False' for key in ('grasp_execution_contact', 'observation_contact'))
    log = candidate.get('executor', row['executor'])
    map_status = ('empty' if log.get('grasp_map_policy') == 'empty_diagnostic'
                  else 'unverified' if candidate else 'not_planned')
    out = dict(trial=row['global_trial'], case=row['case_id'], scene=row['scene_id'],
               method=row['method'], object=row['object_id'], part=row['part_task'],
               part_success=summary['part_success'] == 'True', clean_part_success=clean,
               pickup=summary['physical_success'] == 'True', result=row['official']['result'],
               planning_frame=event.get('frame'), first_execution_contact_stage=phase,
               pregrasp_world=map_status, approach_world=map_status,
               pregrasp_world_ids=[] if map_status == 'empty' else None,
               approach_world_ids=[] if map_status == 'empty' else None,
               archived_planned_sample_count=len(candidate.get('geometry', {}).get('samples', [])),
               contact_in_planning_scene=False if first and map_status == 'empty' else None,
               diagnosis='no_execution_contact')
    if not first:
        return out
    frame, (body, index, point) = first
    link = LINKS[index] if 0 <= index < len(LINKS) else 'panda_link0' if index == -1 else None
    kind = ('table' if body == frame['support_uid'] else 'target' if body == frame['target_uid']
            else 'occluder')
    objects = yaml.safe_load((run/(row['scene_id'] + '.yaml')).read_text())['objects']
    name = 'support' if kind == 'table' else Path(
        objects[frame['object_uids'].index(body)]['object_id']).name
    out.update(contact_kind=kind, contact_object=name, bullet_body_id=body, bullet_link=index,
               robot_link=link, contact_xyz_m=point, physics_step=frame['step'],
               contact_epoch_s=frame['epoch_s'])
    if not event:
        return dict(out, diagnosis='planning_frame_missing')
    lo, hi = (np.asarray(row['audit'][k]) for k in ('bbox_min', 'bbox_max'))
    origin = np.r_[(lo[:2]+hi[:2])/2-.3, lo[2]-.05]
    cloud, raw_support = visibility(run/f'observations_{row["global_trial"]:02d}.npz',
                                    event['frame'], origin, mask, np.asarray(point), kind,
                                    row['known_table_prior']['height_m'])
    dist = float(cKDTree(cloud).query(point)[0]) if len(cloud) else None
    support_dist = float(np.linalg.norm(raw_support-point, axis=1).min()) if len(raw_support) else None
    fused_visible = dist is not None and dist <= SURFACE_RADIUS_M
    visible = fused_visible or support_dist is not None and support_dist <= SURFACE_RADIUS_M
    archived = candidate.get('geometry', {}).get('samples', [])
    stages = ('pregrasp',) if phase.startswith('pregrasp') else ('pregrasp', 'approach')
    planned = [dict(s, stage='pregrasp' if s['stage'] == 'pre' else s['stage']) for s in archived]
    planned = [s for s in planned if s['stage'] in stages]
    replanned = any(entry['replanned'] and entry['stage'] in stages
                    for entry in row['executor'].get('start_reconciliation', []))
    # Query the actual world-space contact point against the known robot hull,
    # independently of observation. Archived samples cannot certify clearance.
    planned_hit = entry_state(planned, mask.hulls, mask, link, np.asarray([point]))
    actual_hit = entry_state(actual, mask.hulls, mask, link, np.asarray([point]))
    if not visible:
        diagnosis = 'no_nearby_observed_surface'
    elif planned_hit:
        diagnosis = 'planned_sample_overlap_at_contact_point'
    elif replanned:
        diagnosis = 'replacement_trajectory_not_archived'
    else:
        diagnosis = 'observed_surface_missing_from_scene' if map_status == 'empty' else 'unresolved'
    return dict(out, nearest_fused_surface_m=dist, nearest_raw_support_m=support_dist,
                fused_surface_near_contact=fused_visible, surface_observed_near_contact=bool(visible),
                planned_sample_overlap=bool(planned_hit) if planned else None,
                first_planned_sample_overlap=planned_hit, first_measured_sample_overlap=actual_hit,
                replacement_trajectory_unavailable=replanned, diagnosis=diagnosis)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    rec = {x['trial']+1: x for x in json.loads((args.run/'state_recordings.json').read_text())}
    with (args.run/'paired_analysis/trials.csv').open() as stream:
        outcomes = {int(x['trial']): x for x in csv.DictReader(stream) if x['method'] in ('G1', 'T1')}
    rows = json.loads((args.run/'trial_records.json').read_text())
    mask = RobotSelfMask(ROBOT_URDF)
    args.output.mkdir(parents=True, exist_ok=True)
    diagnoses = []
    for row in rows:
        trial = row['global_trial']
        if trial in outcomes:
            diagnoses.append(audit(row, outcomes[trial], args.run, rec[trial], mask))
            if len(diagnoses) % 20 == 0:
                print(f'Processed {len(diagnoses)}/{len(outcomes)} trials', flush=True)
    if len(diagnoses) != len(outcomes):
        raise ValueError('Some archived trial IDs were missing')
    fields = sorted({key for row in diagnoses for key in row})
    with (args.output/'trials.csv').open('w') as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(diagnoses)
    stages = Counter((r['method'], r['first_execution_contact_stage'], r['contact_kind'])
                     for r in diagnoses if r['first_execution_contact_stage'])
    result = dict(trials=len(diagnoses), radius_m=SURFACE_RADIUS_M,
                  clean_success=dict(Counter(r['method'] for r in diagnoses if r['clean_part_success'])),
                  diagnoses=dict(Counter(r['diagnosis'] for r in diagnoses)),
                  contact_counts=[dict(method=k[0], stage=k[1], body=k[2], count=v)
                                  for k, v in sorted(stages.items())],
                  details=diagnoses)
    (args.output/'diagnosis.json').write_text(json.dumps(result, indent=2)+'\n')
    print(json.dumps({k: v for k, v in result.items() if k != 'details'}, indent=2))


if __name__ == '__main__':
    main()
