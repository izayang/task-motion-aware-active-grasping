import numpy as np
from active_grasp.graspgen_geometry import author_postprocessed_pose, to_vgn_pose
def pose_key(voxel, rotation):
    return (*voxel, *np.rint(rotation[:, 2]/.15).astype(int),
            *np.rint(abs(rotation[:, 1])/.15).astype(int))
