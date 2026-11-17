"""Task candidates retain their source voxel; sensing stays TSDF + online VGN."""
import numpy as np
from robot_helpers.spatial import Rotation
from vgn.detection import Output, select_local_maxima
from .task_contact_nbv import ContactTaskPolicy


def task_mask(out, task_to_base, compatible):
    axes=Rotation.from_quat(out.rot.reshape(4,-1).T).apply([0.,0.,1.])
    axes=task_to_base.rotation.apply(axes)
    angles=np.rad2deg(np.arccos(np.clip(-axes[:,2],-1,1)))
    return compatible(angles).reshape(out.qual.shape)


class FeedbackTaskPolicy(ContactTaskPolicy):
    """The corrected candidate/history frontend is shared by all new ablations."""
    def activate(self,bbox,view_sphere):
        super().activate(bbox,view_sphere)
        self.pool_trace=[]
        self.candidates=[]

    def filter_grasps(self,out,q):
        self.latest_prediction=out
        masked=Output(np.where(task_mask(out,self.T_base_task,self.compatible),out.qual,0.),
                      out.rot,out.width)
        grasps,qualities=select_local_maxima(self.tsdf.voxel_size,masked,self.qual_thresh)
        candidates=[];inside_count=0
        for grasp,quality in zip(grasps,qualities):
            # This index was generated on a voxel lattice. Preserve it before
            # floating-point frame transforms instead of flooring it later.
            ijk=tuple(int(i) for i in np.rint(grasp.pose.translation/self.tsdf.voxel_size))
            pose=self.T_base_task*grasp.pose
            tip=pose.translation+pose.rotation.apply([0,0,.05])
            if not self.bbox.is_inside(tip):continue
            inside_count+=1
            if self.solve_ee_ik(q,pose*self.T_grasp_ee) is None:continue
            grasp.pose=pose
            grasp.voxel_index=ijk
            candidates.append(dict(grasp=grasp,quality=float(quality),voxel_index=ijk))
        self.candidates=sorted(candidates,key=lambda c:c['quality'],reverse=True)
        self.candidate_count=len(candidates)
        self.pool_trace.append(dict(frame=len(self.views),task=self.task,
            task_local_maxima=len(grasps),inside_target_candidates=inside_count,
            retained_candidates=len(candidates),candidate_qualities=[c['quality'] for c in self.candidates],
            candidate_voxels=[list(c['voxel_index']) for c in self.candidates]))
        return [c['grasp'] for c in self.candidates],[c['quality'] for c in self.candidates]

    def stable_candidates(self):
        result=[]
        for candidate in self.candidates:
            values=self.qual_hist[(slice(None),)+candidate['voxel_index']]
            if np.count_nonzero(values)==self.T and values.mean()>.9:
                result.append(candidate)
        return result

    def best_grasp_prediction_is_stable(self):
        return bool(self.stable_candidates())

    def integrate(self,img,x,q):
        super().integrate(img,x,q)
        self.pool_trace[-1]['stable_candidates']=len(self.stable_candidates())
