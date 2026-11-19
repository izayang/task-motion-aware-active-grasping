"""Verify camera/robot exposure synchronization using URDF forward kinematics."""
import argparse,json
from pathlib import Path
import numpy as np
from active_grasp.expanded_map import RobotSelfMask
ROOT=Path(__file__).resolve().parents[2]
def main():
 p=argparse.ArgumentParser();p.add_argument('batch',type=Path);a=p.parse_args();base=a.batch.resolve()
 fk=RobotSelfMask(ROOT/'assets/franka/panda_arm_hand.urdf');rows=[]
 records=json.loads((base/'trial_records.json').read_text())
 for r in records:
  with np.load(base/f"observations_{r['global_trial']:02d}.npz") as data:
   values={}
   for field in ['joints','exposure_joints']:
    if field not in data:continue
    error=np.array([np.linalg.norm(fk.transforms(q)['camera_depth_optical_frame'][:3,3]-pose[:3,3])
       for q,pose in zip(data[field],data['poses'])])
    values[field]=dict(median_position_error_mm=float(np.median(error)*1000),max_position_error_mm=float(error.max()*1000))
   if 'exposure_joints' in data:
    assert values['exposure_joints']['max_position_error_mm']<.1,values
   if 'target_masks' in data:
    values['max_unlabelled_target_pixels']=int(np.max((data['target_masks']&(data['labels']==0)).sum(axis=(1,2))))
   rows.append(dict(trial=r['global_trial'],method=r['method'],alignment=values))
 out=base/'analysis';out.mkdir(exist_ok=True)
 (out/'sensor_alignment.json').write_text(json.dumps(rows,indent=2)+'\n')
 print('Audited',len(rows),'trials; exposure max mm',max((r['alignment'].get('exposure_joints',{}).get('max_position_error_mm',0) for r in rows),default=0))
if __name__=='__main__':main()
