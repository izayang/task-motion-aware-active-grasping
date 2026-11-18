"""Offline FK audit of commanded hand pose versus the start of closure."""
import argparse,json
from pathlib import Path
import numpy as np
import pybullet as p
from scipy.spatial.transform import Rotation

ROOT=Path(__file__).resolve().parents[2]


def main():
    parser=argparse.ArgumentParser();parser.add_argument('run',type=Path);a=parser.parse_args()
    base=a.run.resolve();rows=json.loads((base/'trial_records.json').read_text())
    meta={m['trial']+1:m for m in json.loads((base/'state_recordings.json').read_text())}
    p.connect(p.DIRECT)
    robot=p.loadURDF(str(ROOT/'assets/franka/panda_arm_hand.urdf'),useFixedBase=True)
    records=[]
    try:
        for row in rows:
            if not row['validation_trace'] or not row['validation_trace'][-1]['candidates']:continue
            frames=[json.loads(l) for l in (base/meta[row['global_trial']]['physics_file']).read_text().splitlines()]
            execution=[f for f in frames if f['phase']=='grasp_execution']
            # First closing motion from the fully open position. Failed plans
            # never close and are deliberately left out of this pose-error audit.
            pair=next(((before,after) for before,after in zip(execution,execution[1:])
                       if sum(before['joints'][9:11])>.075 and sum(after['joints'][9:11])<.075),None)
            if pair is None:continue
            frame=pair[0]
            for j,q in enumerate(frame['joints']):p.resetJointState(robot,j,q)
            link=p.getLinkState(robot,8,computeForwardKinematics=True)
            actual=np.eye(4);actual[:3,3]=link[4];actual[:3,:3]=Rotation.from_quat(link[5]).as_matrix()
            attempts=row.get('executor',{}).get('candidate_attempts',[])
            raw=np.asarray(attempts[-1]['pose'] if attempts else row['validation_trace'][-1]['candidates'][0]['pose'])
            desired=raw.copy()
            if desired[0,0]<0:desired[:3,:3]=desired[:3,:3]@Rotation.from_euler('z',np.pi).as_matrix()
            desired[:3,3]+=(.01-.065)*desired[:3,2]
            target=frame['objects'][frame['object_uids'].index(frame['target_uid'])]
            first=frames[0]['objects'][frames[0]['object_uids'].index(frame['target_uid'])]
            record=dict(trial=row['global_trial'],method=row['method'],task=row['part_task'],scene=row['scene_id'],
                hand_position_error_mm=float(np.linalg.norm(actual[:3,3]-desired[:3,3])*1000),
                hand_rotation_error_deg=float(Rotation.from_matrix(actual[:3,:3].T@desired[:3,:3]).magnitude()*180/np.pi),
                target_shift_before_close_mm=float(np.linalg.norm(np.asarray(target[0])-first[0])*1000),
                close_step=frame['step'],desired_hand=desired.tolist(),actual_hand=actual.tolist())
            records.append(record)
            print(record['trial'],record['method'],record['task'],round(record['hand_position_error_mm'],2),
                  round(record['hand_rotation_error_deg'],2),round(record['target_shift_before_close_mm'],2),flush=True)
    finally:p.disconnect()
    (base/'analysis').mkdir(exist_ok=True)
    (base/'analysis/execution_pose_audit.json').write_text(json.dumps(records,indent=2)+'\n')


if __name__=='__main__':main()
