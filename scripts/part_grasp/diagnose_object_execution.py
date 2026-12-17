"""Read stored observations and physics to diagnose cross-object pickup failures."""
import hashlib
import json
from collections import Counter
from pathlib import Path
import sys
from types import ModuleType
import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/'src'))
# Load the two math-only modules without starting the ROS package initializer.
package = ModuleType('active_grasp')
package.__path__ = [str(ROOT/'src/active_grasp')]
sys.modules['active_grasp'] = package
from active_grasp.graspgen_geometry import to_vgn_pose
from active_grasp.support_grasp_cost import SupportGraspCost


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    source = ROOT/'outputs/catalog_coverage_20261118/combined/analysis/evaluation_records.json'
    all_rows = json.loads(source.read_text())
    active = {o['object_id'] for o in json.loads((ROOT/'data/contact_regions/catalog.json').read_text())['objects']}
    rows = [r for r in all_rows if r['object_id'] in active]
    phases = {p['trial']: p for p in json.loads((source.parent/'phase_contact_audit.json').read_text())}
    current = 'gg_focus_support_best_fast_nomap'
    details = []
    support = SupportGraspCost()
    for row in rows:
        block = ROOT/row['block_directory']
        backend_path = block/f"backend_trace_{row['block_trial']:02d}.json"
        trace = json.loads(backend_path.read_text())[-1]
        selected = next((c for c in row['validation_trace'][-1]['candidates'] if c['result'] == 'ready'), None)
        assert selected is not None
        raw = np.asarray(selected['pose'])
        track = min(trace['tracks'], key=lambda t: np.max(abs(to_vgn_pose(np.asarray(t['pose'])) - raw)))
        mismatch = float(np.max(abs(to_vgn_pose(np.asarray(track['pose'])) - raw)))
        assert mismatch < 1e-5, (row['global_trial'], mismatch)
        contacts = [c for c in phases[row['global_trial']]['contacts_by_link_and_phase']
                    if c['phase'] == 'grasp_execution' and c['kind'] in ('table', 'non_target')]
        audit = row['audit']; executor = row['executor']
        info = dict(trial=row['global_trial'], method=row['method'], object_id=row['object_id'],
            name=row['object_name'], task=row['part_task'], task_name=row['part_task_name'],
            physical_success=row['physical_success'], result=row['official']['result'],
            selected_quality=selected['quality'], selected_priority=track['priority'],
            support_estimate=trace['support_estimate'], selected_support_geometry=track.get('support_geometry'),
            full_approach_fraction=executor.get('approach_fraction'),
            full_retreat_fraction=executor.get('retreat_fraction'),
            position_error_mm=executor.get('hand_position_error_m', 0)*1000 if 'hand_position_error_m' in executor else None,
            rotation_error_deg=executor.get('hand_rotation_error_rad', 0)*180/np.pi if 'hand_rotation_error_rad' in executor else None,
            execution_environment_contacts=contacts, max_lift_mm=audit['max_lift_m']*1000,
            max_bilateral_hold_frames=audit['max_hold_steps'],
            backend_source=str(backend_path.relative_to(ROOT)), backend_sha256=sha(backend_path))
        if row['method'] == current and not row['physical_success']:
            physics_path = Path(row['physics_file'])
            frames = [json.loads(line) for line in physics_path.read_text().splitlines()]
            execution = [f for f in frames if f['phase'] == 'grasp_execution']
            first_close = next((f for f in execution if sum(f['joints'][9:11]) < .075), None)
            start_pose = frames[0]['objects'][0]
            first_contacts = {}; bilateral = 0
            for frame in execution:
                links = set()
                for c in frame['contacts']:
                    if c['body_a'] == frame['robot_uid'] and c['body_b'] == frame['target_uid']:
                        link = c['link_a']
                    elif c['body_b'] == frame['robot_uid'] and c['body_a'] == frame['target_uid']:
                        link = c['link_b']
                    else:
                        continue
                    links.add(link); first_contacts.setdefault(link, frame['step'])
                bilateral += {9, 10}.issubset(links)
            info['physics_evidence'] = dict(source=str(physics_path.relative_to(ROOT)), sha256=sha(physics_path),
                first_observed_closing_step=first_close['step'] if first_close else None,
                closing_detection_note='First measured aperture below 75 mm, not a logged command timestamp.',
                first_target_contact_step_by_robot_link=first_contacts,
                bilateral_contact_frames_during_execution=bilateral,
                end_execution_gripper_width_mm=sum(execution[-1]['joints'][9:11])*1000)
            if first_close:
                p = first_close['objects'][0]
                info['physics_evidence'].update(
                    object_displacement_at_first_closing_mm=float(np.linalg.norm(np.asarray(p[0])-start_pose[0])*1000),
                    object_rotation_at_first_closing_deg=float((Rotation.from_quat(p[1])*Rotation.from_quat(start_pose[1]).inv()).magnitude()*180/np.pi))
        if row['global_trial'] in (30, 32):
            obs_path = block/f"observations_{row['block_trial']:02d}.npz"
            with np.load(obs_path) as data:
                depth, labels, pose = data['depths'][0], data['labels'][0], data['poses'][0]
                fx, fy, cx, cy = data['intrinsic'][:4]
            yy, xx = np.mgrid[0:depth.shape[0]:3, 0:depth.shape[1]:3]
            z = depth[yy, xx]; keep = (labels[yy, xx] == 0) & np.isfinite(z) & (z > .02) & (z < .99)
            x,y,z=xx[keep],yy[keep],z[keep]
            points=np.c_[(x-cx)*z/fx,(y-cy)*z/fy,z]@pose[:3,:3].T+pose[:3,3]
            lo,hi=np.asarray(audit['bbox_min']),np.asarray(audit['bbox_max'])
            outside=(points[:,0]<lo[0])|(points[:,0]>hi[0])|(points[:,1]<lo[1])|(points[:,1]>hi[1])
            all_levels=points[outside,2]
            gated=all_levels[(all_levels>lo[2]-.08)&(all_levels<lo[2]+.06)]
            bins=np.floor(all_levels/.002).astype(int);unique,counts=np.unique(bins,return_counts=True)
            center=(unique[counts.argmax()]+.5)*.002
            selected_levels=all_levels[abs(all_levels-center)<.003]
            recovered_height=float(np.median(selected_levels))
            _,geometry=support.evaluate(np.asarray(track['pose']),recovered_height)
            info['offline_table_filter_diagnostic']=dict(
                source=str(obs_path.relative_to(ROOT)),sha256=sha(obs_path),
                original_z_window_m=[float(lo[2]-.08),float(lo[2]+.06)],
                original_gated_samples=len(gated),outside_non_target_depth_samples=len(all_levels),
                dominant_height_without_bbox_z_gate_m=recovered_height,
                dominant_height_samples=len(selected_levels),
                selected_grasp_geometry_using_recovered_height=geometry,
                note='Offline diagnostic on the same first depth image. No controller change, no new grasp outcome.')
        details.append(info)
    methods={}
    for method in dict.fromkeys(r['method'] for r in rows):
        rs=[r for r in details if r['method']==method]
        methods[method]=dict(n=len(rs),pickups=sum(r['physical_success'] for r in rs),
            objects={oid:dict(n=len(part:=[r for r in rs if r['object_id']==oid]),
                pickups=sum(r['physical_success'] for r in part),
                failed_results=dict(Counter(r['result'] for r in part if not r['physical_success'])),
                no_table_estimate=sum('height_m' not in r['support_estimate'] for r in part))
                for oid in dict.fromkeys(r['object_id'] for r in rs)})
    output=ROOT/'results/development/object_execution_diagnosis_20261118';output.mkdir(parents=True,exist_ok=True)
    result=dict(scope='Offline diagnosis of the existing 104 executions; no new trial or runtime fix.',
        source_records=str(source.relative_to(ROOT)),source_sha256=sha(source),methods=methods,records=details)
    (output/'diagnosis.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    current_rows=[r for r in details if r['method']==current]
    lines=['# Why pickups fail on other objects', '',
        'This audit compares focused and earlier scoring on five objects using the same recorded batch. The endpoint is stable pickup, independent of millimeter-scale part verification. No new simulation was run.', '',
        '| Object | Focused pickups | Earlier pickups | Focused failures by stage |', '|---|---:|---:|---|']
    old='gg_contact_support_best_fast_nomap'
    names={'025_mug':'Mug','043_phillips_screwdriver':'Screwdriver','033_spatula':'Spatula','polyhaven_wooden_spoon':'Wooden spoon','006_mustard_bottle':'Bottle'}
    for oid,s in methods[current]['objects'].items():
        other=methods[old]['objects'][oid]
        lines.append(f"| {names[oid]} | {s['pickups']}/{s['n']} | {other['pickups']}/{other['n']} | {s['failed_results']} |")
    lines += ['', '## Linking observations to code', '',
        '1. All 52 focused trials reached ready with complete approach and retreat paths. Of 21 pickup failures, 16 stopped at approach, arrival or retreat. Five reached closure or lift without a stable hold. Excluding the mug, 21 of 40 succeeded and 19 failed (14 incomplete motions and five unstable grasps).', '',
        '2. Spatula failure yaw 0° had no valid table estimate in six runs. estimate_support used a bounding box lower edge below the visible tabletop and filtered out all samples. SupportGraspCost returned zero. GraspGenPolicy.integrate checks for None, so a failure dictionary prevented retries.', '',
        '3. Even with an estimate, the table penalty only ranks grasps. A near-best pose can still penetrate the table. The diagnostic used an empty grasp map, so a complete planned path could intersect the table or a screen.', '',
        '4. The two failed shaft grasps had position errors of 9.3 and 11.6 mm. Arm links link 4/5 maintained contact with a screen. Spoon failures included hand contact with the table and arm contact with screens. The arrival tolerance is 5 mm / 5°, Relaxing it may leave physical obstructions unresolved.', '',
        '5. Bottle cap 4/4 pickups, versus only 1/4.All three body failures reached the required pose without sustained bilateral contact. In trial 54 the palm pushed the bottle about 15 cm before closure and tipped it by about 94°, Trial 57 never reached simultaneous contact. Trial 117 sustained it for two physics frames. Both closed nearly empty. Inspect approach and closure geometry before revising the part rule.', '',
        'These observations link code to logs. Isolating individual causes requires controlled changes and new closed-loop trials.', '',
        '## Table recheck on the same first frame', '']
    for r in details:
        if 'offline_table_filter_diagnostic' not in r:continue
        t=r['offline_table_filter_diagnostic'];g=t['selected_grasp_geometry_using_recovered_height']
        lines.append(f"- Trial  {r['trial']} trial, original height window {t['original_z_window_m']} m, kept {t['original_gated_samples']} points. Removing the bounding-box filter offline recovered {t['dominant_height_samples']} points near the dominant plane at height {t['dominant_height_without_bbox_z_gate_m']:.4f} m.Minimum selected palm height {g['palm_min_z_m']:.4f} m, Minimum finger height {g['finger_min_z_m']:.4f} m.")
    lines += ['', '## Focused failures by trial', '',
        '| ID | Object / part | Executor outcome | Selected score | Position error mm | Rotation error ° | Contact evidence |', '|---:|---|---|---:|---:|---:|---|']
    for r in current_rows:
        if r['physical_success']:continue
        contact=', '.join(f"{x['kind']} / link {x['link']} / {x['contact_steps']} frames" for x in r['execution_environment_contacts'])
        fmt=lambda v:'—' if v is None else f'{v:.1f}'
        lines.append(f"| {r['trial']} | {r['name']}/{r['task_name']} | {r['result']} | {r['selected_quality']:.3f} | {fmt(r['position_error_mm'])} | {fmt(r['rotation_error_deg'])} | {contact} |")
    lines += ['', '## Controls for the next experiment', '',
        '- Keep the network, NBV, proposals and stopping fixed. Change only the table height filter and retry logic. Verify nonzero table costs on the spatula scenes.',
        '- Distinguish a fingertip brushing the table from deep palm or arm penetration. Check execution even when planning returns ready.',
        '- Check whether pregrasp motion displaces the bottle and whether the fingers enclose its body. Compare scores with a common backend.',
        '- For blocked pairs, remove a screen in a controlled diagnostic. A success without the screen is evidence about the obstruction only.', '',
        'Audit script`scripts/part_grasp/diagnose_object_execution.py`.See diagnosis.json for per-trial fields and source hashes.', '']
    (output/'README.md').write_text('\n'.join(lines))
    print(json.dumps(methods,ensure_ascii=False,indent=2))


if __name__=='__main__':main()
