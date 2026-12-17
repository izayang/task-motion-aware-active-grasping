import unittest
import numpy as np
from scipy.spatial.transform import Rotation
from active_grasp.graspgen_geometry import to_vgn_pose,contact_evidence,CandidateMemory,author_postprocessed_pose,stable_near_best


class AdapterTests(unittest.TestCase):
    def test_better_unstable_candidate_cannot_be_preempted_by_bad_old_pose(self):
        old=dict(priority=.85,history_stable=True);new=dict(priority=.98,history_stable=False)
        self.assertEqual(stable_near_best([old,new],.02),[])
        near=dict(priority=.97,history_stable=True)
        self.assertEqual(stable_near_best([old,near,new],.02),[near])
        self.assertEqual(stable_near_best([old,new]),[old])
    def test_priority_can_change_pool_without_falsifying_native_quality(self):
        low=np.eye(4);low[2,3]=.1
        high=np.eye(4);high[2,3]=.4
        memory=CandidateMemory(window=3,capacity=1,
            priority_fn=lambda pose,q:q-(.2 if pose[2,3]<.2 else 0.))
        memory.update([],[],[low,high],[.99,.9],[dict(compatible=True),dict(compatible=True)])
        self.assertEqual(len(memory.records),1)
        np.testing.assert_array_equal(memory.records[0]['pose'],high)
        self.assertEqual(memory.records[0]['score'],.9)
        self.assertFalse(memory.stable(memory.records[0]))
    def test_ik_preprocessing_includes_camera_forward_flip(self):
        raw=np.eye(4);raw[:3,:3]=Rotation.from_euler('z',140,degrees=True).as_matrix()
        processed=author_postprocessed_pose(raw)
        self.assertGreater(processed[0,0],0)
        np.testing.assert_allclose(processed[:3,3],[0,0,.01],atol=1e-12)
        np.testing.assert_allclose(processed[:3,:3],raw[:3,:3]@Rotation.from_euler('z',np.pi).as_matrix())
    def test_author_execution_recovers_physical_hand_and_closing_axis(self):
        gen=np.eye(4);gen[:3,:3]=Rotation.from_euler('xyz',[20,50,110],degrees=True).as_matrix()
        gen[:3,3]=[.4,.1,.2]
        raw=to_vgn_pose(gen)
        physical=raw[:3,3]+(.01-.065)*raw[:3,2]
        np.testing.assert_allclose(physical,gen[:3,3],atol=1e-12)
        np.testing.assert_allclose(raw[:3,1],gen[:3,0],atol=1e-12)

    def test_body_contact_is_not_reassigned_to_nearby_handle(self):
        points=np.array([[-.01,0,.10],[.01,0,.10],[.009,0,.10]])
        result=contact_evidence(points,np.array([1,2,1]),[np.eye(4)],[1])[0]
        self.assertFalse(result['compatible']);self.assertEqual(result['labels'],[1,2])

    def test_new_samples_cannot_create_stability_and_bad_frame_invalidates(self):
        memory=CandidateMemory(window=3)
        pose=np.eye(4);ok=dict(compatible=True);bad=dict(compatible=False)
        memory.update([],[],[pose],[.9],[ok]);self.assertFalse(memory.stable(memory.records[0]))
        memory.update([.9],[ok],[pose],[.95],[ok]);self.assertEqual(len(memory.records),1)
        self.assertFalse(memory.stable(memory.records[0]))
        memory.update([.9],[ok],[],[],[]);self.assertTrue(memory.stable(memory.records[0]))
        memory.update([.9],[bad],[],[],[]);self.assertFalse(memory.stable(memory.records[0]))


if __name__=='__main__':unittest.main()
