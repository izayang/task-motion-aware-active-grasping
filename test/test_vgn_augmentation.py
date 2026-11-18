"""Check lattice position and orientation together under rigid augmentation."""
import unittest
import numpy as np
from scipy.spatial.transform import Rotation
from vgn.detection import Output
from active_grasp.vgn_augmentation import rotate_grid, restore_prediction


class AugmentationTest(unittest.TestCase):
    def test_rotations_follow_the_physical_lattice(self):
        grid = np.zeros((6,6,6));grid[1,2,3] = .93
        original = np.array([1,2,3]);center = np.array([2.5,2.5,2.5])
        world_rotation = Rotation.from_euler('xyz',[20,35,70],degrees=True)
        for k in range(4):
            turned = rotate_grid(grid,k)
            index = np.argwhere(turned)[0]
            # A moved lattice site determines the physical frame convention.
            frame = Rotation.from_euler('z',-90*k,degrees=True)
            np.testing.assert_allclose(frame.apply(index-center)+center,original,atol=1e-12)
            quaternion = (frame.inv()*world_rotation).as_quat()
            rotations = np.broadcast_to(quaternion[:,None,None,None],(4,6,6,6)).copy()
            restored = restore_prediction(Output(turned,rotations,np.full_like(grid,4.2)),k)
            np.testing.assert_allclose(restored.qual,grid)
            np.testing.assert_allclose(restored.width,4.2)
            actual = Rotation.from_quat(restored.rot[:,1,2,3]).as_matrix()
            np.testing.assert_allclose(actual,world_rotation.as_matrix(),atol=1e-12)


if __name__ == '__main__':unittest.main()
