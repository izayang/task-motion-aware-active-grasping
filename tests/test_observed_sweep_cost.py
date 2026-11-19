"""Geometric regressions: free closing gap, hand occupancy and approach sweep."""
import sys
from pathlib import Path
from types import ModuleType
import unittest
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
package = ModuleType('active_grasp')
package.__path__ = [str(ROOT/'src/active_grasp')]
sys.modules['active_grasp'] = package
from active_grasp.observed_sweep_cost import ObservedHandSweepCost
from active_grasp.graspgen_geometry import author_postprocessed_pose, to_vgn_pose


class HandSweepTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.model = ObservedHandSweepCost()
        cls.pose = np.eye(4)
        cls.hand = author_postprocessed_pose(to_vgn_pose(cls.pose)) @ cls.model.grasp_hand

    def counts(self, local_points):
        points = np.asarray(local_points) @ self.hand[:3,:3].T + self.hand[:3,3]
        return self.model.evaluate(points, self.pose[None])[1][0]

    def test_closing_gap_is_free(self):
        self.assertEqual(self.counts([[0.,0.,.1]]), 0)

    def test_palm_and_approach(self):
        self.assertEqual(self.counts([[0.,0.,.03]]), 1)
        self.assertEqual(self.counts([[0.,0.,-.03]]), 1)
        self.assertEqual(self.counts([[0.,0.,-.09]]), 0)

    def test_empty_space_does_not_imply_hidden_collision(self):
        costs, counts = self.model.evaluate(np.empty((0,3)), self.pose[None])
        self.assertEqual(counts[0], 0)
        self.assertEqual(costs[0], 0.)


if __name__=='__main__':
    unittest.main()
