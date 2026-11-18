"""Small task-conditioned extension with shared controls for a paired pilot.

Both geometry and task-weighted variants use identical task filtering and
task-compatible quality history. Original sensing, VGN and control stay intact.
"""
import numpy as np
from robot_helpers.spatial import Rotation
from .nbv import NextBestView
from .timer import Timer
from .task_motion_score import direction_weights,visible_rear_indices


class TaskNextBestView(NextBestView):
    def __init__(self,task='top',weighted=False):
        self.task=task
        self.weighted=weighted
        super().__init__()

    def activate(self,bbox,view_sphere):
        super().activate(bbox,view_sphere)
        self.latest_prediction=None
        self.decision_trace=[]

    def compatible(self,angles):
        if self.task=='unconstrained':return np.ones_like(np.asarray(angles),dtype=bool)
        if self.task=='top':return np.asarray(angles)<=30
        if self.task=='side':return (np.asarray(angles)>=60)&(np.asarray(angles)<=120)
        raise ValueError(self.task)

    def filter_grasps(self,out,q):
        self.latest_prediction=out
        grasps,qualities=super().filter_grasps(out,q)
        angles=[np.rad2deg(np.arccos(np.clip(-g.pose.rotation.as_matrix()[2,2],-1,1))) for g in grasps]
        mask=self.compatible(angles)
        return [g for g,keep in zip(grasps,mask) if keep],[s for s,keep in zip(qualities,mask) if keep]

    def integrate(self,img,x,q):
        super().integrate(img,x,q)
        # Shared across both experimental methods: quality from an incompatible
        # direction cannot make a task-compatible prediction appear stable.
        out=self.latest_prediction
        rotations=Rotation.from_quat(out.rot.reshape(4,-1).T)
        axes=self.T_base_task.rotation.apply(rotations.apply([0.,0.,1.]))
        angles=np.rad2deg(np.arccos(np.clip(-axes[:,2],-1,1)))
        self.qual_hist[(len(self.views)-1)%self.T]=np.where(self.compatible(angles).reshape(out.qual.shape),out.qual,0)

    def update(self,img,x,q):
        if len(self.views)>self.max_views or self.best_grasp_prediction_is_stable():
            self.done=True
            return
        with Timer('state_update'):
            self.integrate(img,x,q)
        with Timer('view_generation'):
            views=self.generate_views(q)
        if not views:
            self.done=True
            self.info['no_reachable_view']=True
            return
        with Timer('ig_computation'):
            fields,metadata=direction_weights(self.latest_prediction,self.tsdf.voxel_size,self.bbox,self.T_base_task,self.task)
            indices=[visible_rear_indices(self,v,self.downsample) for v in views]
            raw=np.array([len(ids) for ids in indices],dtype=float)
            task_gains=np.array([fields[tuple(ids.T)].sum() for ids in indices],dtype=float)
            gains=task_gains if self.weighted else raw
        with Timer('cost_computation'):
            costs=np.array([self.cost_fn(v) for v in views])
        utilities=gains/max(float(gains.sum()),1e-12)-costs/max(float(costs.sum()),1e-12)
        i=int(np.argmax(utilities))
        self.vis.ig_views(self.base_frame,self.intrinsic,views,utilities)
        # Same low-gain test for both variants. Without a task-compatible grasp,
        # keep exploring until the original maximum cap rather than execute an
        # incompatible grasp or stop solely because generic geometry gain is low.
        gain=float(raw.max())
        if gain<self.min_gain and len(self.views)>self.T and self.best_grasp is not None:
            self.done=True
        self.x_d=views[i]
        self.decision_trace.append(dict(frame=len(self.views),task=self.task,weighted=self.weighted,
                                       geometry_gains=raw.tolist(),task_gains=task_gains.tolist(),
                                       chosen=i,selected_pose=self.x_d.as_matrix().tolist(),field=metadata))
