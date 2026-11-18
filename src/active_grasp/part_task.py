"""Part constraints and a memory made exclusively from observed labelled depth."""
from dataclasses import dataclass
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation


@dataclass(frozen=True)
class PartTask:
    name: str
    allowed_parts: tuple
    approach: str = 'unconstrained'

    def __post_init__(self):
        if not self.allowed_parts or any(int(x)<=0 for x in self.allowed_parts):
            raise ValueError('Specify positive visible-surface part IDs')
        if self.approach not in ('unconstrained','top','side'):
            raise ValueError('Unknown optional approach constraint')


class ObservedPartMap:
    """No mesh, identity-to-shape database, object pose, or hidden label input."""
    def __init__(self, voxel_size=.002):
        self.voxel_size=voxel_size;self.cells={}
        self.points=np.empty((0,3));self.labels=np.empty(0,int);self.tree=None

    def integrate(self, depth, labels, camera_to_base, intrinsic):
        if depth.shape!=labels.shape:raise ValueError('Depth/part image shape mismatch')
        yy,xx=np.nonzero((labels>0)&np.isfinite(depth)&(depth>.02)&(depth<.999))
        z=depth[yy,xx]
        local=np.c_[(xx-intrinsic.cx)*z/intrinsic.fx,
                    (yy-intrinsic.cy)*z/intrinsic.fy,z]
        pose=np.asarray(camera_to_base)
        points=local@pose[:3,:3].T+pose[:3,3]
        ids=labels[yy,xx].astype(int)
        # Keep different labels in the same spatial voxel separate, especially
        # across thin inner/outer mug walls. Never fill unseen cells.
        keys=np.c_[np.floor(points/self.voxel_size).astype(int),ids]
        unique,inverse=np.unique(keys,axis=0,return_inverse=True)
        sums=np.zeros((len(unique),3));np.add.at(sums,inverse,points)
        counts=np.bincount(inverse)
        for key,total,count in zip(unique,sums,counts):
            key=tuple(key);old=self.cells.get(key)
            self.cells[key]=(total,count) if old is None else (old[0]+total,old[1]+count)
        self.points=np.array([v[0]/v[1] for v in self.cells.values()]).reshape(-1,3)
        self.labels=np.array([k[3] for k in self.cells],int)
        self.tree=cKDTree(self.points) if len(self.points) else None
        return dict(visible_pixels=len(z),visible_allowed_ids=sorted(set(ids.tolist())),
                    accumulated_surface_points=len(self.points))

    def nearest(self, points):
        points=np.asarray(points).reshape(-1,3)
        if self.tree is None:return np.full(len(points),np.inf),np.zeros(len(points),int)
        distances,indices=self.tree.query(points)
        return distances,self.labels[indices]

    def allowed_points(self, task):
        return self.points[np.isin(self.labels,task.allowed_parts)]


def contact_estimates(centers, rotations, widths, memory, task, tolerance=.012):
    """Approximate bilateral pad evidence, not a physical-success certificate.

    Use three locations along the finger pad, in the original VGN grasp frame.
    Each finger's closest observed target surface must be within 12 mm and
    carry an allowed label. Searching ALL labels prevents projecting a body
    grasp onto a nearby handle just because the handle is the allowed region.
    """
    centers=np.asarray(centers).reshape(-1,3);rotations=np.asarray(rotations).reshape(-1,3,3)
    widths=np.asarray(widths)
    depth=np.array([.035,.045,.055])
    mid=centers[:,None,:]+depth[None,:,None]*rotations[:,None,:,2]
    offsets=widths[:,None,None]/2*rotations[:,None,:,1]
    points=np.stack([mid+offsets,mid-offsets],axis=1) # grasp, finger, pad sample, xyz
    distances,labels=memory.nearest(points)
    distances=distances.reshape(-1,2,3);labels=labels.reshape(-1,2,3)
    best=distances.argmin(axis=2)
    d=np.take_along_axis(distances,best[...,None],axis=2)[...,0]
    l=np.take_along_axis(labels,best[...,None],axis=2)[...,0]
    selected=np.take_along_axis(points,best[...,None,None],axis=2)[:,:,0,:]
    allowed=(d<=tolerance)&np.isin(l,task.allowed_parts)
    keep=allowed.all(axis=1)&(widths>=.003)&(widths<=.08)
    return keep,dict(distances=d,labels=l,points=selected)


def prediction_contacts(prediction, voxel_size, task_to_base, memory, task, threshold=.2):
    ids=np.argwhere(prediction.qual>threshold)
    mask=np.zeros_like(prediction.qual,dtype=bool)
    if not len(ids):return mask,dict(hypotheses=0,compatible=0)
    pose=np.asarray(task_to_base)
    rotations=pose[:3,:3]@Rotation.from_quat(prediction.rot[:,ids[:,0],ids[:,1],ids[:,2]].T).as_matrix()
    centers=(ids*voxel_size)@pose[:3,:3].T+pose[:3,3]
    widths=prediction.width[tuple(ids.T)]*voxel_size
    keep,evidence=contact_estimates(centers,rotations,widths,memory,task)
    mask[tuple(ids.T)]=keep
    return mask,dict(hypotheses=len(ids),compatible=int(keep.sum()),
                    max_compatible_quality=float(prediction.qual[mask].max()) if keep.any() else None,
                    compatible_above_author_threshold=int((prediction.qual[mask]>.9).sum()),
                    contact_distance_tolerance_m=.012,requires_both_fingers=True)
