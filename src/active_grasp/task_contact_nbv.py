"""Contact-information scoring within the existing ActiveGrasp closed loop."""
import itertools
import numpy as np

from .planned_camera import PlannedTaskPolicy
from .task_motion_score import visible_rear_indices
from .task_contact_score import contact_hypotheses,contact_utilities,combine_information


class ContactTaskPolicy(PlannedTaskPolicy):
    score_method='geometry'
    view_library='original'
    task_weight=.8

    def generate_views(self,q):
        if self.view_library=='original':
            return super().generate_views(q)
        if self.view_library!='wide':
            raise ValueError(self.view_library)
        views=[]
        for theta,phi in itertools.product(np.deg2rad([15,30,45,60]),np.arange(8)*np.pi/4):
            view=self.view_sphere.get_view(theta,phi)
            if self.solve_cam_ik(q,view):
                views.append(view)
        return views

    def gains(self,views):
        indices=[visible_rear_indices(self,v,self.downsample) for v in views]
        geometry=np.asarray([len(i) for i in indices],float)
        cloud=self.world_tsdf.get_scene_cloud().voxel_down_sample(.01)
        cloud=np.asarray(cloud.points)+self.world_origin
        intr={k:getattr(self.intrinsic,k) for k in ('fx','fy','cx','cy','width','height')}
        poses=[v.as_matrix() for v in views]
        task_fields={};contact_gains={};combined={}
        # Both tasks scored on exactly the same observed state for a diagnostic
        # counterfactual. Both G and T pay this instrumentation cost equally.
        tasks = ('top','side','unconstrained') if self.task == 'unconstrained' else ('top','side')
        for task in tasks:
            hypotheses=contact_hypotheses(self.latest_prediction,self.tsdf.voxel_size,
                self.T_base_task.as_matrix(),self.bbox.min,self.bbox.max,task)
            gains,metadata=contact_utilities(hypotheses,poses,cloud,self.camera_frames,
                self.depth_frames,intr)
            contact_gains[task]=gains.tolist()
            task_fields[task]=metadata
            combined[task]=combine_information(geometry,gains,self.task_weight).tolist()
        return geometry,np.asarray(combined[self.task]),dict(
            method='contact_information',task=self.task,score_method=self.score_method,
            view_library=self.view_library,task_weight=self.task_weight,geometry_weight=1-self.task_weight,
            movement_cost_weight=0.,contact_gains=contact_gains,combined_scores=combined,
            task_fields=task_fields,observed_cloud_points=len(cloud))
