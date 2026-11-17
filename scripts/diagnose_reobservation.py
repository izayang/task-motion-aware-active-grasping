"""Audit saved sensing/validation traces and depth; never change online policy.

Sample counts are point-event counts: the same world point can occur in
multiple validation events. A stable grasp is NOT a validated executable grasp.
"""
import argparse
from collections import Counter
import json
from pathlib import Path
import statistics
import sys

import numpy as np
import active_grasp

ROOT = Path(__file__).resolve().parents[2]
active_grasp.__path__.append(str(ROOT / 'active_grasp_project/src/active_grasp'))
from active_grasp.task_contact_score import project
from active_grasp.corridor_observation import seen_free


def depth_categories(points, poses, depths, intrinsic, far_clip=1.):
    """Exclusive categories using all depth available at this validation.

    Best ray margin distinguishes never viewed workspace from measured surfaces
    in front of the samples. This cannot identify whether a surface is an
    obstacle, the target, support, or robot without additional evidence.
    """
    n = len(points)
    projected = np.zeros(n, bool)
    in_range = np.zeros(n, bool)
    measured = np.zeros(n, bool)
    best_margin = np.full(n, -np.inf)
    for pose, depth in zip(poses, depths):
        uv, z, valid = project(points, pose, intrinsic)
        projected |= valid
        valid &= z + .006 < far_clip
        in_range |= valid
        ids = np.flatnonzero(valid)
        xy = uv[ids].astype(int)
        d = depth[xy[:, 1], xy[:, 0]]
        ok = np.isfinite(d) & (d > 0) & (d <= far_clip + .001)
        measured[ids[ok]] = True
        best_margin[ids[ok]] = np.maximum(best_margin[ids[ok]], np.minimum(d[ok], far_clip) - z[ids[ok]])
    category = np.full(n, 'surface_in_front', dtype=object)
    category[measured & (best_margin >= 0)] = 'surface_within_6mm'
    category[in_range & ~measured] = 'no_valid_depth'
    category[projected & ~in_range] = 'only_out_of_sensor_range'
    category[~projected] = 'never_in_image'
    assert not seen_free(points, poses, depths, intrinsic, far_clip=far_clip).any(), 'Saved unknown points already free'
    return dict(Counter(category)), category


def trial_diagnosis(row, run):
    obs = row['observation_trace']
    vals = row['validation_trace']
    pool = {x['frame']: x for x in row['pool_trace']}
    first_stable = next((x['frame'] for x in obs if x['stable']), None)
    validation_frames = {x['frame'] for x in vals}
    decisions = row['path_decisions']
    counts = Counter()
    for x in obs:
        f = x['frame']
        if f in validation_frames:
            reason = 'validation_frame'
        elif not x['stable']:
            reason = 'no_retained_task_candidate' if not pool[f]['retained_candidates'] else 'candidate_history_not_stable'
        elif not x['validation_eligible']:
            reason = 'stable_but_candidate_blocked'
        elif f < x['feedback_cooldown_until']:
            reason = 'stable_but_global_cooldown'
        else:
            active = [d for d in decisions if d['frame'] < f]
            assert active and x['phase'] == 'camera_motion'
            assert any(v['frame'] <= active[-1]['frame'] for v in vals)
            reason = 'stable_eligible_waiting_recovery_endpoint'
        counts[reason] += 1
    unknown = []
    with np.load(run / f"observations_{row['global_trial']:02d}.npz") as data:
        poses, depths = data['poses'], data['depths']
        intr = dict(zip(('fx', 'fy', 'cx', 'cy', 'width', 'height'), data['intrinsic']))
        assert len(poses) == len(obs) == row['vgn_calls']
        for i, event in enumerate(vals):
            if not event.get('unknown_points'):
                continue
            points = np.asarray(event['unknown_points'])
            f = event['frame']
            categories, _ = depth_categories(points, poses[:f], depths[:f], intr)
            nf = vals[i + 1]['frame'] if i + 1 < len(vals) else len(poses)
            next_free = seen_free(points, poses[:nf], depths[:nf], intr, far_clip=1.)
            final_free = seen_free(points, poses, depths, intr, far_clip=1.)
            lo, hi = np.asarray(row['audit']['bbox_min']), np.asarray(row['audit']['bbox_max'])
            inside = ((points >= lo) & (points <= hi)).all(axis=1)
            local = (points-poses[f-1][:3, 3]) @ poses[f-1][:3, :3]
            unknown.append(dict(frame=f, count=len(points), free_fraction=event['best_free_fraction'],
                categories=categories, inside_target_bbox=int(inside.sum()),
                above_target_top=int((points[:, 2] > hi[2]).sum()),
                behind_current_camera_near_plane=int((local[:, 2] <= .02).sum()),
                sample_z_min_m=float(points[:, 2].min()), sample_z_max_m=float(points[:, 2].max()),
                next_validation_frame=nf, next_validation_newly_free=int(next_free.sum()),
                final_newly_free=int(final_free.sum())))
    actions = []
    for d in decisions:
        prior = [v for v in vals if v['frame'] <= d['frame']]
        reason = prior[-1]['result'] if prior else 'before_first_stable_candidate'
        c = d['chosen']
        actions.append(dict(frame=d['frame'], after=reason,
            selected_corridor_gain=d['corridor_gains'][c] if c is not None else None,
            max_corridor_gain=max(d['corridor_gains'], default=0),
            motion_s=d.get('execution', {}).get('wall_s')))
    return dict(trial=row['global_trial'], method=row['method'], scene=row['scene_id'], task=row['task'],
        frames=len(obs), first_task_candidate=next((x['frame'] for x in row['pool_trace'] if x['retained_candidates']), None),
        first_stable=first_stable, frames_after_first_stable=len(obs)-first_stable if first_stable else None,
        first_validation=vals[0]['result'] if vals else None,
        search_s=row['official']['search_time'], task_success=row['task_success'],
        frame_states=dict(counts), validation_results=dict(Counter(v['result'] for v in vals)),
        validation_timeline=[dict(frame=v['frame'], result=v['result'],
            candidates=len(v['candidates']), reasons=dict(Counter(a['reason'] for c in v['candidates'] for a in c['attempts']))) for v in vals],
        unknown=unknown, actions=actions)


def aggregate(rows):
    result = {}
    for method in sorted({r['method'] for r in rows}):
        rs = [r for r in rows if r['method'] == method]
        sums = lambda field: dict(sum((Counter(r[field]) for r in rs), Counter()))
        events = [e for r in rs for e in r['unknown']]
        actions = [e for r in rs for e in r['actions']]
        result[method] = dict(trials=len(rs), task_success=sum(r['task_success'] for r in rs),
            mean_frames=statistics.mean(r['frames'] for r in rs),
            mean_search_s=statistics.mean(r['search_s'] for r in rs),
            mean_first_stable=statistics.mean(r['first_stable'] for r in rs if r['first_stable'] is not None),
            mean_frames_after_first_stable=statistics.mean(r['frames_after_first_stable'] for r in rs if r['first_stable'] is not None),
            first_stable_by_frame12=sum(r['first_stable'] is not None and r['first_stable'] <= 12 for r in rs),
            first_candidate_by_frame12=sum(r['first_task_candidate'] is not None and r['first_task_candidate'] <= 12 for r in rs),
            first_validation=dict(Counter(r['first_validation'] for r in rs)),
            validation_results=sums('validation_results'), frame_states=sums('frame_states'),
            unknown_events=len(events), unknown_point_events=sum(e['count'] for e in events),
            unknown_categories=dict(sum((Counter(e['categories']) for e in events), Counter())),
            unknown_inside_target_bbox=sum(e['inside_target_bbox'] for e in events),
            unknown_above_target_top=sum(e['above_target_top'] for e in events),
            unknown_behind_current_camera_near_plane=sum(e['behind_current_camera_near_plane'] for e in events),
            camera_actions=len(actions), actions_after=dict(Counter(e['after'] for e in actions)),
            unknown_recovery_actions_with_all_zero_endpoint_gain=sum(e['after']=='observe_unknown_corridor' and e['max_corridor_gain']==0 for e in actions),
            by_task={task:dict(trials=len(group),
                mean_first_candidate=statistics.mean(r['first_task_candidate'] for r in group),
                mean_first_stable=statistics.mean(r['first_stable'] for r in group),
                mean_frames=statistics.mean(r['frames'] for r in group))
                for task in ('top', 'side') if (group := [r for r in rs if r['task']==task])},
            ready_after_previous_unknown=[dict(trial=r['trial'], old_unknown=e['count'], resolved=e['next_validation_newly_free'])
                for r in rs for e in r['unknown'] if any(v['frame']==e['next_validation_frame'] and v['result']=='ready' for v in r['validation_timeline'])])
    return result


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('run', type=Path)
    parser.add_argument('--method', action='append')
    args = parser.parse_args()
    run = args.run.resolve()
    source = json.loads((run/'trial_records.json').read_text())
    rows = []
    for row in source:
        if args.method and row['method'] not in args.method:
            continue
        rows.append(trial_diagnosis(row, run))
        print(f"audited trial {row['global_trial']}: {row['method']}", flush=True)
    output = dict(scope='Offline read of saved depth and logs; no rollout, no policy modification.',
        limitations=['Stable/eligible does not imply full action validation would pass.',
            'Unknown-point categories count repeated point-events, not unique volume.',
            'Missing task candidates cannot be separated into geometry and network error from these traces alone.'],
        summary=aggregate(rows), trials=rows)
    dest = run/'analysis/reobservation_diagnosis.json'
    dest.parent.mkdir(exist_ok=True)
    dest.write_text(json.dumps(output, ensure_ascii=False, indent=2)+'\n')
    print(json.dumps(output['summary'], ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
