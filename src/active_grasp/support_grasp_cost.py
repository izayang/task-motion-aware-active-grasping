"""Soft grasp cost from a supplied/measured horizontal plane and known hand.

No object model/pose or simulator support height is read. This module neither
fills free space nor rejects a candidate: the planner and physical audit remain
separate. Defaults retain the earlier penetration dead zones; zero dead zones
are an optional known-plane scoring ablation, never a hard rejection.
"""
from pathlib import Path
import numpy as np
import trimesh
from .graspgen_geometry import to_vgn_pose,author_postprocessed_pose


def estimate_support(depth,labels,camera_pose,intrinsic,bbox_min,bbox_max):
    """Known horizontal-table assumption; height from non-target depth only."""
    yy,xx=np.mgrid[0:depth.shape[0]:3,0:depth.shape[1]:3]
    z=depth[yy,xx];keep=(labels[yy,xx]==0)&np.isfinite(z)&(z>.02)&(z<.99)
    x,y,z=xx[keep],yy[keep],z[keep]
    local=np.c_[(x-intrinsic['cx'])*z/intrinsic['fx'],(y-intrinsic['cy'])*z/intrinsic['fy'],z]
    points=local@camera_pose[:3,:3].T+camera_pose[:3,3]
    outside=(points[:,0]<bbox_min[0])|(points[:,0]>bbox_max[0])|(points[:,1]<bbox_min[1])|(points[:,1]>bbox_max[1])
    # The shared ROI has padding and can extend below the table for a thin,
    # tilted tool; its lower face is not a measured support height.
    levels=points[outside & (points[:,2]>bbox_min[2]-.08)&(points[:,2]<bbox_min[2]+.06),2]
    if len(levels)<50:return None,dict(source='observed_depth',reason='insufficient_table_samples',samples=len(levels))
    bins=np.floor(levels/.002).astype(int);unique,counts=np.unique(bins,return_counts=True)
    center=(unique[np.argmax(counts)]+.5)*.002
    selected=levels[abs(levels-center)<.003]
    if len(selected)<50:return None,dict(source='observed_depth',reason='no_dominant_horizontal_level',samples=len(selected))
    height=float(np.median(selected))
    return height,dict(source='first_observed_non_target_depth',assumption='horizontal_planar_table',
        height_m=height,samples=len(selected),median_absolute_deviation_m=float(np.median(abs(selected-height))))


class SupportGraspCost:
    def __init__(self,mesh_root=None,palm_tolerance=.003,finger_tolerance=.005):
        self.palm_tolerance=float(palm_tolerance)
        self.finger_tolerance=float(finger_tolerance)
        if mesh_root is None:
            mesh_root=Path(__file__).resolve().parents[2]/'assets/franka/meshes/collision'
        root=Path(mesh_root)
        self.palm=np.asarray(trimesh.load(root/'hand.obj',process=False).vertices)
        finger=np.asarray(trimesh.load(root/'finger.obj',process=False).vertices)
        left=finger+[0,.04,.0584]
        right=finger*np.array([-1,-1,1])+[0,-.04,.0584]
        self.fingers=np.concatenate([left,right])

    def evaluate(self,gen_pose,table_height):
        if table_height is None:return 0.,dict(available=False)
        raw=author_postprocessed_pose(to_vgn_pose(gen_pose))
        hand=raw.copy();hand[:3,3]-=.065*hand[:3,2]
        palm_z=(self.palm@hand[:3,:3].T+hand[:3,3])[:,2].min()
        finger_z=(self.fingers@hand[:3,:3].T+hand[:3,3])[:,2].min()
        palm_penetration=max(float(table_height-self.palm_tolerance-palm_z),0.)
        finger_penetration=max(float(table_height-self.finger_tolerance-finger_z),0.)
        cost=palm_penetration+.5*finger_penetration
        return cost,dict(available=True,palm_min_z_m=float(palm_z),finger_min_z_m=float(finger_z),
            palm_penetration_after_tolerance_m=palm_penetration,
            finger_penetration_after_tolerance_m=finger_penetration,
            palm_tolerance_m=self.palm_tolerance,finger_tolerance_m=self.finger_tolerance,hard_rejection=False)
