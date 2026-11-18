"""Observed-part filtering and task-region information inside online ActiveGrasp."""
import json,os,time
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
from vgn.detection import Output
from .feedback_policy import FeedbackTaskPolicy
from .part_task import PartTask,ObservedPartMap,prediction_contacts
from .task_motion_score import visible_rear_indices
from .task_contact_score import combine_information


class PartTaskPolicy(FeedbackTaskPolicy):
    region_task=None
    part_scoring=True

    def configure_part_task(self, task, scoring=True):
        if not isinstance(task,PartTask):raise TypeError('Expected PartTask')
        self.region_task=task;self.task=task.approach;self.part_scoring=scoring

    def activate(self,bbox,view_sphere):
        self.part_map=ObservedPartMap();self.semantic_trace=[];self.part_frames=[]
        self.frame_epochs=[];self.region_mask=None;self.pending_labels=None
        super().activate(bbox,view_sphere)

    def integrate(self,img,x,q):
        if self.pending_labels is None:raise RuntimeError('Missing synchronized visible-part image')
        labels=self.pending_labels.copy()
        meta=self.part_map.integrate(img,labels,x.as_matrix(),self.intrinsic)
        meta.update(frame=len(self.views)+1,task=self.region_task.name,
            allowed_parts=list(self.region_task.allowed_parts),
            visible_allowed_pixels=int(np.isin(labels,self.region_task.allowed_parts).sum()))
        self.semantic_trace.append(meta);self.part_frames.append(labels);self.frame_epochs.append(time.time())
        super().integrate(img,x,q)
        # TaskNextBestView writes direction-only history; add part compatibility
        # afterwards so a high score at a forbidden part cannot certify stability.
        self.qual_hist[(len(self.views)-1)%self.T]*=self.region_mask
        self.pool_trace[-1]['stable_candidates']=len(self.stable_candidates())

    def filter_grasps(self,out,q):
        self.region_mask,metadata=prediction_contacts(out,self.tsdf.voxel_size,
            self.T_base_task.as_matrix(),self.part_map,self.region_task)
        masked=Output(np.where(self.region_mask,out.qual,0),out.rot,out.width)
        # Mask BEFORE local maxima: a nearby high-quality forbidden body grasp
        # must not suppress a weaker allowed handle grasp.
        result=super().filter_grasps(masked,q)
        self.latest_prediction=out
        self.pool_trace[-1]['part_filter']=metadata
        self.semantic_trace[-1].update(metadata)
        return result

    def gains(self,views):
        indices=[visible_rear_indices(self,v,self.downsample) for v in views]
        geometry=np.asarray([len(i) for i in indices],float)
        allowed=self.part_map.allowed_points(self.region_task)
        regional=np.zeros(len(views))
        sigma=.025
        if getattr(self,'information_mode',None)=='focused':
            from .focused_contact import observed_part_scale
            sigma=observed_part_scale(allowed,self.tsdf.voxel_size)
        # Weight only unknown/behind-surface TSDF samples already used by the
        # author's information metric. The ROI comes from PAST visible labels,
        # never from a hidden part mesh or a configured object location.
        if len(allowed):
            tree=cKDTree(allowed)
            for i,ids in enumerate(indices):
                points=self.T_base_task.apply(ids*self.tsdf.voxel_size)
                if len(points):
                    d=tree.query(points)[0]
                    regional[i]=np.exp(-.5*(d/sigma)**2).sum()
        combined=combine_information(geometry,regional,.8)
        self.weighted=self.part_scoring
        return geometry,combined,dict(method='observed_part_region_information',
            task=self.region_task.name,approach=self.task,allowed_parts=list(self.region_task.allowed_parts),
            observed_allowed_points=len(allowed),region_sigma_m=sigma,task_weight=.8,
            geometry_weight=.2,region_gains=regional.tolist(),combined_scores=combined.tolist(),
            fallback='geometry_until_part_becomes_visible' if not len(allowed) else None,
            no_hidden_labels=True)

    def deactivate(self):
        super().deactivate()
        out=Path(os.environ['BASELINE_OUTPUT']);previous=out/'trial_records.json'
        trial=1+(len(json.loads(previous.read_text())) if previous.exists() else 0)
        np.savez_compressed(out/f'observations_{trial:02d}.npz',
            depths=np.asarray(self.depth_frames,dtype=np.float32),poses=np.asarray(self.camera_frames),
            labels=np.asarray(self.part_frames,dtype=np.uint16),joints=np.asarray(self.joint_frames),
            epochs=np.asarray(self.frame_epochs),
            intrinsic=np.array([self.intrinsic.fx,self.intrinsic.fy,self.intrinsic.cx,self.intrinsic.cy,
                                self.intrinsic.width,self.intrinsic.height]))
        (out/f'part_trace_{trial:02d}.json').write_text(json.dumps(self.semantic_trace,indent=2)+'\n')
