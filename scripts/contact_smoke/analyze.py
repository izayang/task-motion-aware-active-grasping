"""Offline-only physical contact audit. Never imported by an online controller."""
import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
import trimesh

REPO = Path(__file__).resolve().parents[2]
DATA = REPO/'data/contact_regions'
METHODS = {'original': 'Upstream ActiveGrasp', 'current_relaxed': 'Development · Full checks',
           'author_aligned': 'Development · Original executor'}


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def closest(mesh, points):
    # Exact search over ALL triangles, preserving source face order. No rtree needed.
    triangles = mesh.triangles
    indices, distances = [], []
    for point in points:
        surface = trimesh.triangles.closest_point(triangles, np.broadcast_to(point, (len(triangles), 3)))
        d2 = np.sum((surface-point)**2, axis=1)
        index = int(np.argmin(d2))
        indices.append(index); distances.append(float(np.sqrt(d2[index])))
    return np.asarray(indices), np.asarray(distances)


def contacts_on_target(frame):
    for c in frame['contacts']:
        if c['body_a'] == frame['robot_uid'] and c['body_b'] == frame['target_uid']:
            link, point = c['link_a'], c['point_b']
        elif c['body_b'] == frame['robot_uid'] and c['body_a'] == frame['target_uid']:
            link, point = c['link_b'], c['point_a']
        else:
            continue
        if link in (9, 10):
            yield link, point, c['normal_force_n']


def audit_contacts(row, physics, tolerance=.003, annotation_provider=None):
    oid = row['object_id']
    asset = json.loads((DATA/'simulation'/oid/'asset.json').read_text())
    if annotation_provider is None:
        annotation = json.loads((DATA/'annotations'/f'{oid}.json').read_text())
        labels = np.load(DATA/'annotations'/f'{oid}.npz')['face_part_ids']
    else:
        annotation, labels = annotation_provider.get(oid)
    mesh = trimesh.load(REPO / asset['source_obj'], process=False)
    assert sha(REPO / asset['source_obj']) == annotation['source_obj_sha256']
    assert len(labels) == len(mesh.faces)
    # Stable end-of-trial contact is the part-compliance measure. Failed trials
    # are still described using their last contacting frame, never counted successes.
    if row['physical_success']:
        selected = physics[-30:]
        scope = 'last 30 physics frames (0.5s) of successful lift'
    else:
        selected = next(([f] for f in reversed(physics) if list(contacts_on_target(f))), [])
        scope = 'last finger-target contacting frame; failure diagnostic only'
    points, links, forces, steps = [], [], [], []
    bilateral_every_frame = bool(selected)
    for f in selected:
        pose = f['objects'][f['object_uids'].index(f['target_uid'])]
        rotation = Rotation.from_quat(pose[1]).as_matrix()
        cs = list(contacts_on_target(f))
        bilateral_every_frame &= {9,10}.issubset({c[0] for c in cs})
        for link, point, force in cs:
            points.append((np.asarray(point)-pose[0]) @ rotation + asset['source_center_m'])
            links.append(link); forces.append(force); steps.append(f['step'])
    ids, distances = closest(mesh, points)
    part_ids = np.where(distances <= tolerance, labels[ids], 0).astype(int) if len(ids) else np.empty(0,int)
    part_names = {int(k):v for k,v in annotation['parts'].items()}; part_names[0]='Unknown (over 3 mm from mesh)'
    finger_parts = {str(link): [part_names[int(x)] for x in sorted(set(part_ids[np.asarray(links)==link]))] for link in (9,10)}
    tasks = {t['id']: dict(name=t['name'], allowed_parts=t['allowed_parts'],
                posthoc_compatible_success=bool(row['physical_success'] and bilateral_every_frame and
                    len(part_ids) and all(int(x) in t['allowed_parts'] for x in part_ids))) for t in annotation['tasks']}
    return dict(scope=scope,contact_distance_tolerance_m=tolerance,
        bilateral_every_audited_frame=bilateral_every_frame, finger_parts=finger_parts,
        max_surface_distance_m=float(distances.max()) if len(distances) else None,
        unknown_contacts=int(np.count_nonzero(part_ids==0)), tasks=tasks,
        samples=[dict(step=int(s),finger=int(l),part=int(p),part_name=part_names[int(p)],
                      surface_distance_m=float(d),force_n=float(f),source_point=point.tolist(),source_face=int(face))
            for s,l,p,d,f,point,face in zip(steps,links,part_ids,distances,forces,points,ids)])


def failure_reason(row, physics):
    if row['physical_success']: return 'Lifted and held'
    if row['selected_angle_deg'] is None:
        return 'No executable grasp selected. Reason '+row['stop_reason']
    phases={f['phase'] for f in physics}
    if 'grasp_execution' not in phases: return 'Stopped before execution. Reason '+row['stop_reason']
    if row['audit']['max_hold_steps'] > 0: return 'Lifted with both fingers, then dropped'
    if row['audit']['first_bilateral_contact_angle_deg'] is None:
        return 'Execution started without bilateral contact'
    return 'Bilateral contact without a stable lift'


def main():
    parser=argparse.ArgumentParser(); parser.add_argument('run',type=Path); args=parser.parse_args()
    base=args.run.resolve(); out=base/'analysis'; out.mkdir(exist_ok=True)
    records=json.loads((base/'trial_records.json').read_text())
    plan=json.loads((base/'experiment_plan.json').read_text())
    alignment='execution_ablation' in plan
    metadata=json.loads((base/'state_recordings.json').read_text())
    result=[]
    for row in records:
        meta=next(m for m in metadata if m['trial']==row['global_trial']-1)
        physics_path=base/meta['physics_file']; state_path=base/meta['state_file']
        physics=[json.loads(line) for line in physics_path.read_text().splitlines()]
        contact=audit_contacts(row,physics)
        extents=np.subtract(row['audit']['bbox_max'],row['audit']['bbox_min'])
        item={k:row[k] for k in ['global_trial','scene_id','object_id','object_name','method','config','physical_success','vgn_calls','stop_reason']}
        item.update(execution_result=row['official']['result'],
            execution_profile=row.get('grasp_execution_profile','checked'),
            entered_grasp_execution=any(f['phase']=='grasp_execution' for f in physics),
            total_task_s=float(row['official'].get('search_time',0)+row['official'].get('grasp_time',0)),
            search_time_s=row['official'].get('search_time',0),grasp_time_s=row['official'].get('grasp_time',0),
            bbox_extents_m=extents.tolist(),tsdf_extent_exceeded=bool(np.any(extents[:2]>.3) or extents[2]>.25),
            final_lift_m=row['audit']['final_lift_m'],failure_reason=failure_reason(row,physics),
            support_contact_steps=row['audit']['robot_support_contact_steps'],
            nonfinger_target_contact_steps=row['audit']['nonfinger_target_contact_steps'],
            source_state_file=str(state_path),state_sha256=sha(state_path),physics_file=str(physics_path),
            physics_sha256=sha(physics_path),contact_audit=contact,
            view_decisions=len(row['path_decisions']),
            max_candidate_count=max((t.get('candidate_count',0) for t in row['observation_trace']),default=0) if row['method']!='original' else None,
            validation_results=Counter(v.get('result','unknown') for v in row['validation_trace']),
            validation_failures=Counter(a.get('reason','unknown') for v in row['validation_trace']
                for c in v.get('candidates',[]) for a in c.get('attempts',[]) if a.get('reason')!='ready'))
        result.append(item)
        print(item['global_trial'],item['method'],item['physical_success'],contact['finger_parts'],flush=True)
    (out/'records.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    summary={m:dict(trials=len(rs:=[r for r in result if r['method']==m]),successes=sum(r['physical_success'] for r in rs),
                mean_task_time_s=float(np.mean([r['total_task_s'] for r in rs])),
                mean_frames=float(np.mean([r['vgn_calls'] for r in rs]))) for m in METHODS
                if any(r['method']==m for r in result)}
    (out/'summary.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2)+'\n')
    lines=['# Annotated objects · Unconstrained pickup diagnosis (2026-11-17)','',
        '**Part labels were withheld. Contact regions were evaluated after execution. The results describe unconstrained pickup.**','',
        'Two fixed orientations per object (0°, 90°), One object, no external occlusion, original scale. See the trial table for poses. Upstream code was unchanged. A shared adapter disabled the reset-time VGN filter to include difficult objects.',
        '', 'The development build keeps feedback checks, contact scoring and a motion weight of 0.25 with relaxed checks in unknown regions. All directions are allowed. Known geometry, self-collision checks and physical contacts remain active. The systems differ in multiple components.','',
        'A pickup requires a final lift over 2 cm with bilateral contact held for at least 30 physics frames at 60 Hz (0.5 s). Wall time covers search and execution without reset. Frames count fusion RGB-D / VGN inference steps, including repeated viewpoints.','',
        '## Summary','', '| System | Successful pickups | Mean time over all trials | Mean frames |','|---|---:|---:|---:|']
    if alignment:
        lines[6]='Both variants share the camera map, planner, VGN, view scoring, 0.25 motion weight, stability checks and unrestricted direction. The older one separates target geometry and checks the full approach/lift. The newer one uses the original grasp sequence after stable selection. It plans pregrasp against the local TSDF hull, clears the scene, approaches, closes and lifts. Development uses RRTConnect and the reference uses RRTstar. This changes the full verification/execution branch. No single threshold explains the results. Physical collisions stay active.'
    for m,s in summary.items(): lines.append(f"| {METHODS[m]} | {s['successes']}/{s['trials']} | {s['mean_task_time_s']:.1f} s | {s['mean_frames']:.1f} |")
    lines+=['','## Individual trials','','| ID | Object and pose | System | Outcome | Elapsed | Frames | Finger 9 / 10 Contact region |','|---:|---|---|---|---:|---:|---|']
    for r in result:
        c=r['contact_audit']; parts=' / '.join(', '.join(c['finger_parts'][str(l)]) or 'No contact' for l in (9,10))
        lines.append(f"| {r['global_trial']} | {r['scene_id']} | {METHODS[r['method']]} | {r['failure_reason']} | {r['total_task_s']:.1f}s | {r['vgn_calls']} | {parts} |")
    lines+=['','## Retrospective contact compliance','','All significant contacts of both fingers during the last 0.5 s (normal force >0.01 N)must belong to the allowed union. Distances over 3 mm from the original visual mesh are unresolved. Nearest faces are queried on the complete mesh in the object frame at each step.','',
        '| Successful runs | Matching part tasks after execution |','|---|---|']
    for r in result:
        if r['physical_success']:
            names=[x['name'] for x in r['contact_audit']['tasks'].values() if x['posthoc_compatible_success']]
            lines.append(f"| {r['global_trial']} · {r['scene_id']} | {', '.join(names) or 'None or unresolved'} |")
    lines+=['','## Before execution in the development build','','Checks include repeated gripper symmetries and IK branches for the same grasp. known_collision refers to the planning map. target_geometry_unresolved indicates no target geometry could be identified for permitted finger contact.','',
        '| ID | Object | Peak candidates per frame | Check counts | Motion branch failure |','|---:|---|---:|---|---|']
    for r in result:
        if r['method']!='original' and not r['physical_success']:
            lines.append(f"| {r['global_trial']} | {r['object_name']} | {r['max_candidate_count']} | {dict(r['validation_results'])} | {dict(r['validation_failures'])} |")
    lines+=['','## Scope and verification','',
        '- Two trials per method and object are diagnostic. The mug pilot is separate in pilot_mug. Fixed seeds do not control asynchronous sensing and planning.',
        ('- Video rendering followed all runs. Timing estimates are diagnostic given the small sample.' if alignment else
         '- Some runs overlapped with offline video rendering. Treat timing as diagnostic.'),
        '- The rim was merged into the inner and outer walls. Only contact audits were recomputed. Trajectories and pickup outcomes are unchanged.',
        '- The run log compute.json confirms CUDA on an RTX 5080 with PyTorch 2.7.1+cu128. A separate CPU diagnostic did not reflect the simulation hardware.',
        '- VHACD collision meshes use approximate mass and inertia without real-world calibration.',
        '- The hammer and spatula may exceed the original 0.3 m TSDF. Scale was preserved. See records.json for bounds and flags.',
        '- Pickup and part compliance do not establish successful tool use.',
        '- Part-conditioned NBV, external occlusion, automatic part recognition and pose estimation were outside the experiment.',
        '- Input and source hashes../experiment_plan.json, ../protocol.json, Controller log ../controller.log, Per-frame contact evidence ../physics_trial_*.jsonl.',
        '- records.json Source hashes, per-finger regions, surface distances and contacts are retained. This analysis was offline.','']
    (out/'report.md').write_text('\n'.join(lines))


if __name__=='__main__': main()
