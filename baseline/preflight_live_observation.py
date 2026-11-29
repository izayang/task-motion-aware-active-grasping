"""Development-only ROS simulation probe. Withhold grasp execution to measure the complete observation window."""
import hashlib
import os
import runpy
import time
from pathlib import Path
import numpy as np
import rospy
root=Path(os.environ['BASELINE_ROOT'])
part=runpy.run_path(str(root/'scripts/part_grasp/run_trials.py'))
from active_grasp.controller import ViewHalfSphere


class DevelopmentObservationProbe(part['PartGraspController']):
    def observe(self,phase):
        n=len(self.policy.views)
        super().observe(phase)
        if len(self.policy.views)>n:
            self.observation_trace[-1].update(stamp=int(self.last_depth_stamp),depth_hash=hashlib.sha256(self.latest_depth_msg.data).hexdigest())
        if self.stop_reason=='quality_history_stable':
            self.stop_reason=None
    def search_prepared_grasp(self,bbox):
        self.view_sphere=ViewHalfSphere(bbox,self.min_z_dist)
        self.policy.activate(bbox,self.view_sphere)
        self.search_start=time.monotonic(); self.last_depth_stamp=None
        self.phase_callback('observation')
        try:
            self.observe('initial')
            if self.mode=='stationary':
                while not self.stop_reason and not rospy.is_shutdown():
                    self.observe('stationary'); rospy.sleep(.04)
            else:
                _,camera,q=self.get_state()
                delta=camera.translation-self.view_sphere.center
                az=np.degrees(np.arctan2(delta[1],delta[0]))
                if self.mode == 'arc':
                    route=[90,135,180,225]
                    if abs((az-225+180)%360-180)<abs((az-90+180)%360-180):
                        route.reverse()
                elif self.mode in ('arc_negative','arc_positive'):
                    start=round(az/45)*45
                    sign=1 if self.mode=='arc_positive' else -1
                    route=[int((start+sign*offset)%360) for offset in (0,45,90)]
                else:
                    raise ValueError(self.mode)
                for phi in route:
                    if self.stop_reason:break
                    _,_,q=self.get_state()
                    theta=(45 if phi==180 else 60) if self.mode=="arc" else (30 if phi==route[0] else 60)
                    x=self.view_sphere.get_view(np.radians(theta),np.radians(phi))
                    self.phase_callback('view_planning');self.refresh_observed_scene()
                    tr,path=self.plan_ranked_views([x],q,np.ones(1))
                    rec=dict(phi=phi,feasible=path[0]['feasible'],frame=len(self.policy.views))
                    self.path_decisions.append(rec)
                    if tr[0] is None:continue
                    self.phase_callback('observation_motion')
                    self.policy.x_d=x
                    ex=self.execute_observation_path(tr[0])
                    rec.update(success=ex.get('success',False),blocked=ex.get('replan_observation',False))
                    self.observe('arrival')
                self.stop_reason=self.stop_reason or 'development_route_complete'
        finally:
            self.policy.done=True;self.policy.deactivate()
        return None
def configure(c,r):
    part['configure'](c,r);c.mode=r['diagnostic']
part['shared'].main(controller_factory=DevelopmentObservationProbe,configure_trial=configure)
