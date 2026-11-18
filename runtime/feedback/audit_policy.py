"""Archive the actual observation stream without changing policy decisions."""
import json,os,time
from pathlib import Path
import numpy as np
from active_grasp.feedback_policy import FeedbackTaskPolicy


class AuditedTaskPolicy(FeedbackTaskPolicy):
    def activate(self,bbox,view_sphere):
        super().activate(bbox,view_sphere)
        self.audit_frame_epochs=[]

    def integrate(self,img,x,q):
        epoch=time.time()
        super().integrate(img,x,q)
        self.audit_frame_epochs.append(epoch)

    def deactivate(self):
        super().deactivate()
        out=Path(os.environ['BASELINE_OUTPUT']);previous=out/'trial_records.json'
        trial=1+(len(json.loads(previous.read_text())) if previous.exists() else 0)
        np.savez_compressed(out/f'observations_{trial:02d}.npz',
            depths=np.asarray(self.depth_frames,dtype=np.float32),poses=np.asarray(self.camera_frames),
            joints=np.asarray(self.joint_frames),epochs=np.asarray(self.audit_frame_epochs),
            intrinsic=np.array([self.intrinsic.fx,self.intrinsic.fy,self.intrinsic.cx,self.intrinsic.cy,
                                self.intrinsic.width,self.intrinsic.height]))
