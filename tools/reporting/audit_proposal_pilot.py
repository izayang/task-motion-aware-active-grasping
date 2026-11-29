"""Audit preregistered pilot outcomes from Bullet contacts, independent of the policy."""
import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path
import sys
import zipfile

import numpy as np
import pybullet as bullet

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/'scripts/contact_smoke'))
from analyze import audit_contacts, contacts_on_target
sys.path.insert(0, str(ROOT/'scripts/part_grasp'))
from frozen_annotations import FrozenAnnotations
from contact_success import ContactSuccessEvaluator


def read(path):
    return json.loads(path.read_text())


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def direction_ok(direction, angle):
    if direction == 'unconstrained':
        return True
    if direction not in ('top','side'):
        raise ValueError(direction)
    return angle is not None and (angle <= 30 if direction == 'top' else 60 <= angle <= 120)


def contact_kinds(frame):
    for c in frame['contacts']:
        if c['body_a'] == frame['robot_uid']:
            other, link = c['body_b'], c['link_a']
        elif c['body_b'] == frame['robot_uid']:
            other, link = c['body_a'], c['link_b']
        else:
            continue
        if other == frame['support_uid']:
            yield 'table'
        elif other == frame['target_uid']:
            if link not in (9,10):
                yield 'nonfinger_target'
        elif other in frame['object_uids']:
            yield 'occluder'


def terminal_pickup(frames, start_z):
    target_index = frames[0]['object_uids'].index(frames[0]['target_uid'])
    held = [f['objects'][target_index][0][2] - start_z > .02 and
            {9, 10}.issubset(link for link, _, force in contacts_on_target(f) if force > .01)
            for f in frames[-30:]]
    return len(held)==30 and all(held)


def contact_angle(joints):
    if joints is None:
        return None
    client=bullet.connect(bullet.DIRECT)
    try:
        arm=bullet.loadURDF(str(ROOT/'assets/franka/panda_arm_hand.urdf'),useFixedBase=True,physicsClientId=client)
        for j,q in enumerate(joints):
            bullet.resetJointState(arm,j,q,physicsClientId=client)
        quat=bullet.getLinkState(arm,7,computeForwardKinematics=True,physicsClientId=client)[5]
        z_axis=bullet.getMatrixFromQuaternion(quat)[8]
        return float(np.rad2deg(np.arccos(np.clip(-z_axis,-1,1))))
    finally:
        bullet.disconnect(client)


def evaluate_part(row, frames, annotations, evaluator):
    if not row['physical_success']:
        return False, None
    contact = audit_contacts(row, frames, annotation_provider=annotations)
    result = evaluator.audit(dict(row,contact_audit=contact))
    return result['success'], result['criterion_force_fraction_by_finger']


def audit_row(row, rec, run, annotations, evaluator):
    number = row['global_trial']
    assert rec['scene_id']==row['scene_id'] and rec['trial']+1==number
    physics_path = run/rec['physics_file']
    with physics_path.open() as f:
        frames = [json.loads(s) for s in f]
    assert len(frames)==rec['physics_frames'] and rec['physics_rate_hz']==60 and frames
    assert all(b['step']==a['step']+1 for a,b in zip(frames,frames[1:]))
    truth = row['audit']
    physical = terminal_pickup(frames, truth['target_initial_z_m'])
    assert physical==row['physical_success']
    first_contact=next((f for f in frames if {9,10}.issubset(
        link for link,_,_ in contacts_on_target(f))),None)
    first_joints=first_contact['joints'] if first_contact else None
    angle=contact_angle(first_joints)
    recorded_angle=truth['first_bilateral_contact_angle_deg']
    assert (angle is None and recorded_angle is None) or np.isclose(angle,recorded_angle,atol=1e-4)
    part, shares = evaluate_part(row,frames,annotations,evaluator)
    compatible = part and direction_ok(row['task'],angle)
    phase_contacts = {}
    for f in frames:
        if f['phase'] in ('initialization','finished'):
            continue
        for kind in set(contact_kinds(f)):
            phase_contacts.setdefault(f['phase'], Counter())[kind] += 1
    obs_m = joint_rad = 0.
    for a,b in zip(frames,frames[1:]):
        if b['phase'] in ('initialization','finished'):
            continue
        joint_rad += np.linalg.norm(np.subtract(b['joints'][:7],a['joints'][:7]))
        if b['phase'] in ('observation','observation_motion','view_planning'):
            obs_m += np.linalg.norm(np.subtract(b['camera_link_xyz'],a['camera_link_xyz']))
    events = row['validation_trace']
    attempts = [c for event in events for c in event.get('candidates',[])]
    details = Counter(c['result'] for c in attempts)
    checks = [c['executor']['approach_surface_check'] for c in attempts
              if 'approach_surface_check' in c['executor']]
    rechecks = [e['approach_surface_check'] for e in row['executor'].get('start_reconciliation', [])
                if 'approach_surface_check' in e]
    observation = row['observation_trace']
    milestones = {}
    if row['method']!='original':
        trace = read(run/f'part_trace_{number:02d}.json')
        assert len(trace)==len(observation)
        milestones['first_visible_frame'] = next((t['frame'] for t in trace if t['visible_allowed_pixels']>0), None)
        milestones['first_candidate_frame'] = next((t['frame'] for t in observation if t['candidate_count']>0), None)
        milestones['first_eligible_frame'] = next((t['frame'] for t in observation if t['validation_eligible']), None)
        milestones['first_ready_frame'] = next((e['frame'] for e in events if e.get('result')=='ready'),None)
        milestones['max_visible_part_pixels'] = max(t['visible_allowed_pixels'] for t in trace)
        milestones['max_compatible_hypotheses'] = max(t['compatible'] for t in trace)
        milestones['max_compatible_quality'] = max((t['max_compatible_quality'] for t in trace
                                                    if t['max_compatible_quality'] is not None),default=None)
        milestones['backend_quality_threshold'] = trace[0]['backend_quality_threshold']
        for name in ('first_visible','first_candidate','first_eligible'):
            index = milestones[name+'_frame']
            milestones[name+'_s'] = observation[index-1]['elapsed_s'] if index is not None else None
        # The validation frame precedes planning. Use the actual handoff time.
        milestones['execution_entry_s'] = next((e['epoch_s']-row['phase_events'][0]['epoch_s']
            for e in row['phase_events'] if e['phase']=='grasp_execution'),None)
    info = row['official']
    return dict(trial=number,case_id=row['case_id'],scene=row['scene_id'],arm=row['ablation_arm'],
        cohort=row['cohort'],part=row['part_task'],direction=row['task'],angle_deg=angle,
        first_bilateral_joints=first_joints,
        physical=physical,part_success=part,task_success=compatible,
        clean_task_success=bool(compatible and not phase_contacts),force_shares=shares,
        phase_contact_frames=phase_contacts,view_frames=info['view_count'],
        task_s=info.get('search_time',0)+info.get('grasp_time',0),observation_m=obs_m,total_joint_rad=joint_rad,
        milestones=milestones,result=info['result'],stop_reason=row['stop_reason'],validation_outcomes=details,
        validations=[dict(frame=e['frame'],result=e['result'],candidates=[
            dict(track=c.get('track_id'),result=c['result'],
                 table_block=c.get('geometry',{}).get('gross_table_blocked'))
            for c in e.get('candidates',[])]) for e in events],
        corridor_views=[dict(frame=d['frame'],chosen=d['chosen'],weight=d['corridor_recovery_weight'])
                        for d in row['path_decisions'] if d.get('corridor_recovery_weight',0)>0],
        max_plans_per_validation=max((len(e.get('candidates',[])) for e in events),default=0),
        final_checks=len(checks),final_checks_blocked=sum(c['blocked'] for c in checks),
        approach_rechecks=len(rechecks),approach_rechecks_blocked=sum(c['blocked'] for c in rechecks),
        recovery=[e for e in row['feedback_trace'] if 'recovery_decision' in e],
        physics_file=rec['physics_file'],physics_sha256=sha(physics_path),initial_q=truth['initial_q'],
        initial_objects=truth['initial_objects'])


def audit(run, partial, limit=None):
    protocol = read(run/'protocol.json')
    assert sha(run/'experiment_plan.json')==protocol['plan_sha256']
    assert sha(run/'evaluation_protocol.json')==protocol['evaluation_protocol_sha256']
    plan = read(run/'experiment_plan.json')['trials']
    records = read(run/'trial_records.json')
    recordings = {r['trial']+1:r for r in read(run/'state_recordings.json')}
    if not partial:
        assert len(plan)==len(records)==len(recordings)
    annotations = FrozenAnnotations(run)
    for obj in {r['object_id'] for r in plan}:
        for ext in ('.json','.npz'):
            name = obj+ext
            content = annotations.read('data/contact_regions/annotations/'+name)
            assert hashlib.sha256(content).hexdigest()==protocol['source_sha256']['benchmarks/occlusion/annotations/'+name]
    evaluator = ContactSuccessEvaluator(read(run/'evaluation_protocol.json'),label_loader=annotations.labels)
    results = []
    for i,(r,expected) in enumerate(zip(records[:limit],plan),1):
        if i not in recordings and partial:
            continue
        assert r['global_trial']==i and all(r[k]==v for k,v in expected.items())
        results.append(audit_row(r,recordings[i],run,annotations,evaluator))
        print(i,results[-1]['arm'],results[-1]['task_success'],flush=True)
    name = 'partial_audit.json' if partial else 'audited_trials.json'
    path = run/name
    temp = path.with_suffix('.tmp')
    temp.write_text(json.dumps(results,indent=2,ensure_ascii=False)+'\n')
    temp.replace(path)


def verify_windows(archive_path):
    """Verify the export using only the public assets and the terminal-window archive."""
    with zipfile.ZipFile(archive_path) as archive:
        meta = json.loads(archive.read('index.json'))
        annotations = FrozenAnnotations(archive_path.parent)
        annotations.hashes = meta['annotation_hashes']
        evaluator = ContactSuccessEvaluator(meta['evaluation_protocol'],label_loader=annotations.labels)
        for row in meta['trials']:
            frames = [json.loads(line) for line in archive.read(row['file']).splitlines()]
            assert len(frames)==30 and frames[-1]['step']-frames[0]['step']==29
            assert terminal_pickup(frames,row['initial_z_m'])==row['physical_success']
            part, shares = evaluate_part(row,frames,annotations,evaluator)
            assert (part,shares)==(row['part_success'],row['force_shares'])
            angle=contact_angle(row['first_bilateral_joints'])
            assert (angle is None and row['angle_deg'] is None) or np.isclose(angle,row['angle_deg'],atol=1e-4)
            assert (part and direction_ok(row['direction'],angle))==row['task_success']
        print('Verified terminal windows for',len(meta['trials']),'trials')


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run',type=Path)
    parser.add_argument('--partial',action='store_true')
    parser.add_argument('--verify-windows',action='store_true',help='Input is the exported terminal_windows.zip')
    args=parser.parse_args()
    if args.verify_windows:
        verify_windows(args.run.resolve())
    else:
        audit(args.run.resolve(),args.partial)
