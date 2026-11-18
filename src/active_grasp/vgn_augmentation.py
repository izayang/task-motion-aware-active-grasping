"""Rigid quarter-turn test-time augmentation, without changing voxel scale.

Only rotate the observed TSDF lattice around its vertical axis. Predictions
are transformed back to the ORIGINAL task frame before part filtering or IK.
No interpolation, shape completion, rescaling or hidden geometry is used.
"""
import numpy as np
from scipy.spatial.transform import Rotation
from vgn.detection import Output


def rotate_grid(grid, quarter_turns):
    return np.ascontiguousarray(np.rot90(grid, quarter_turns % 4, axes=(0, 1)))


def restore_prediction(prediction, quarter_turns):
    k = quarter_turns % 4
    # np.rot90: new[i,j] = old[j,N-1-i] for k=1, hence new axes
    # correspond to a -90 degree rotation in the original physical frame.
    frame_rotation = Rotation.from_euler('z', -90*k, degrees=True)
    rotations = frame_rotation * Rotation.from_quat(prediction.rot.reshape(4, -1).T)
    quaternion_grid = rotations.as_quat().T.reshape(prediction.rot.shape)
    return Output(
        np.ascontiguousarray(np.rot90(prediction.qual, -k, axes=(0, 1))),
        np.ascontiguousarray(np.rot90(quaternion_grid, -k, axes=(1, 2))),
        np.ascontiguousarray(np.rot90(prediction.width, -k, axes=(0, 1))),
    )
