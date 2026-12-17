"""Regression cases for a sparse direction in an otherwise full pool."""
import unittest
import numpy as np
from scipy.spatial.transform import Rotation
from active_grasp.graspgen_geometry import CandidateMemory
from active_grasp.direction_diversity import approach_group


class SparseDirectionTests(unittest.TestCase):
    def pool(self, protect_top=False):
        memory = CandidateMemory(window=2, capacity=4, direction_reserve=2, accelerated=True)
        for i in range(4):
            pose = np.eye(4)
            pose[:3, :3] = Rotation.from_euler('x', 180 if i < 3 else 90, degrees=True).as_matrix()
            pose[0, 3] = .03*i
            score = .95 if i < 3 else .85
            history = [score, score] if protect_top and i < 3 else []
            memory.records.append(dict(id=i, pose=pose, score=score, priority=score,
                history=history, evidence=dict(compatible=True)))
        memory.next_id = 4
        extra = memory.records[-1]['pose'].copy()
        extra[0, 3] += .1
        return memory, extra

    def test_sparse_family_takes_a_spare_slot_instead_of_replacing_itself(self):
        memory, extra = self.pool()
        memory.update([.95, .95, .95, .85], [dict(compatible=True)]*4,
                      [extra], [.5], [dict(compatible=True)])
        self.assertEqual(sum(approach_group(r['pose']) == 2 for r in memory.records), 2)
        self.assertIn(3, [r['id'] for r in memory.records])

    def test_no_spare_slot_must_not_downgrade_its_own_family(self):
        memory, extra = self.pool(protect_top=True)
        memory.update([.95, .95, .95, .85], [dict(compatible=True)]*4,
                      [extra], [.5], [dict(compatible=True)])
        self.assertIn(3, [r['id'] for r in memory.records])
        self.assertNotIn(4, [r['id'] for r in memory.records])


if __name__ == '__main__':
    unittest.main()
