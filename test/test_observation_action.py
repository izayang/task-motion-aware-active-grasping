import unittest
import numpy as np
from active_grasp.observation_action import projected_history_delay,prefix_samples,prefer_reference,rank_observation_actions


class ObservationActionTests(unittest.TestCase):
    def test_stability_projection_uses_existing_history_and_current_score(self):
        row=dict(history=[.9]*4,score=.9)
        self.assertAlmostEqual(projected_history_delay(row,12,.8,.25),2.)
        self.assertIsNone(projected_history_delay(dict(history=[.7],score=.7),12,.8,.25))
        self.assertEqual(projected_history_delay(dict(history=[.9]*12,score=.9),12,.8,.25),0.)

    def test_prefix_uses_actual_waypoints_before_full_destination(self):
        path=dict(points=[dict(t=t,q=[t]*7) for t in [0.,.5,1.,2.,3.,6.]])
        samples=prefix_samples(path,2.)
        self.assertEqual([s['t'] for s in samples],[1.,2.])
        self.assertIs(samples[-1],path['points'][3])

    def test_prefix_cannot_extrapolate_past_the_planned_trajectory(self):
        path=dict(points=[dict(t=t) for t in [0.,1.,2.]])
        self.assertEqual([s['t'] for s in prefix_samples(path,5.)],[1.,2.])

    def test_reference_is_only_a_near_best_eligible_tie_break(self):
        cs=[dict(track_id=1,quality=.95,priority=.95),dict(track_id=2,quality=.94,priority=.94)]
        self.assertEqual(prefer_reference(cs,dict(track_id=2))[0]['track_id'],2)
        self.assertEqual(prefer_reference(cs,dict(track_id=3)),cs)
        cs[1]['priority']=.85
        self.assertEqual(prefer_reference(cs,dict(track_id=2)),cs)
        self.assertEqual([c['track_id'] for c in cs],[1,2])

    def paths(self):
        return [dict(observation_action=dict(geometry=[1.,1.,1.],region=[1.,1.,1.],pairs=[
            dict(view=0,track_id=10,utility=1.,total_cost_s=12.),
            dict(view=1,track_id=20,utility=.99,total_cost_s=2.)])),{},{}]

    def test_joint_total_cost_can_promote_a_similarly_informative_prefix(self):
        scores,chosen,log=rank_observation_actions([.4,.39,.1],self.paths())
        self.assertEqual(chosen,1);self.assertEqual(log['selected_pair']['track_id'],20)
        self.assertTrue(log['applied']);self.assertTrue(log['changed'])

    def test_unresolved_best_keeps_original_selection_and_scores(self):
        original=np.array([.3,.2,.4]);scores,chosen,log=rank_observation_actions(original,self.paths())
        np.testing.assert_array_equal(scores,original);self.assertEqual(chosen,2);self.assertFalse(log['applied'])

    def test_rejected_camera_path_cannot_be_restored_by_joint_score(self):
        scores,chosen,log=rank_observation_actions([-np.inf,.39,.1],self.paths())
        self.assertEqual(chosen,1);self.assertTrue(np.isneginf(scores[0]))

    def test_same_grasp_evidence_and_motion_must_form_one_pair(self):
        paths=self.paths();paths[0]['observation_action']['pairs']=[
            dict(view=0,track_id=10,utility=1.,total_cost_s=20.),
            dict(view=0,track_id=11,utility=.1,total_cost_s=1.),
            dict(view=1,track_id=20,utility=.8,total_cost_s=4.)]
        _,chosen,log=rank_observation_actions([.4,.39,.1],paths)
        self.assertEqual(chosen,1);self.assertEqual(log['selected_pair']['track_id'],20)

    def test_unexecuted_suffix_information_is_not_credited(self):
        paths=self.paths();meta=paths[0]['observation_action']
        meta['geometry']=[100.,1.,1.];meta['region']=[100.,1.,1.]
        meta['prefix_fields']={0:dict(geometry=0.,region=0.),1:dict(geometry=1.,region=1.)}
        _,chosen,_=rank_observation_actions([.4,.39,.1],paths,cost_weight=0.)
        self.assertEqual(chosen,1)


if __name__=='__main__':unittest.main()
