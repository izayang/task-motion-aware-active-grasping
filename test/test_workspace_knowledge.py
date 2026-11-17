"""Evidence provenance must never silently turn arbitrary unknown into free."""
import sys
from pathlib import Path
import unittest
import numpy as np
import active_grasp
active_grasp.__path__.append(str(Path(__file__).resolve().parents[1]/'src/active_grasp'))
from active_grasp.workspace_knowledge import FreeSpacePrior,WorkspaceKnowledge


class WorkspaceTests(unittest.TestCase):
    def make(self):
        return WorkspaceKnowledge(FreeSpacePrior((.15,-.4,.5),(.85,.4,.85)))

    def test_legacy_gate_is_exactly_depth_evidence(self):
        k=self.make();points=np.array([[.5,0,.6],[.5,0,.3],[.5,0,.7]])
        free,prior,info=k.classify(points,[False,False,True],False)
        np.testing.assert_equal(free,[False,False,True])
        self.assertEqual(info['prior_only_samples_used'],0)

    def test_prior_cannot_free_unknown_near_target_or_outside_volume(self):
        k=self.make();points=np.array([[.5,0,.6],[.5,0,.3],[.95,0,.6],[.5,0,.505]])
        free,_,_=k.classify(points,[False]*4,True)
        np.testing.assert_equal(free,[True,False,False,False])

    def test_observation_and_prior_have_distinct_provenance(self):
        k=self.make();p=np.array([[.5,0,.6],[.5,0,.3],[.5,0,.4]])
        free,_,info=k.classify(p,[False,True,False],True)
        np.testing.assert_equal(free,[True,True,False])
        self.assertEqual(info['observed_free_samples'],1)
        self.assertEqual(info['prior_only_samples_used'],1)
        self.assertEqual(info['unresolved_samples'],1)

    def test_observed_contradiction_revokes_prior_for_rest_of_trial(self):
        k=self.make();k.update_observed_surface([[.5,0,.6]])
        k.update_observed_surface([])
        free,_,info=k.classify([[.5,0,.7]],[False],True)
        self.assertFalse(free[0]);self.assertTrue(info['prior_contradicted'])

    def test_surface_outside_declared_volume_does_not_revoke_prior(self):
        k=self.make();k.update_observed_surface([[.5,0,.4]])
        self.assertTrue(k.classify([[.5,0,.6]],[False],True)[0][0])

    def test_empty_sampling_and_bad_configuration_cannot_pass(self):
        self.assertEqual(self.make().classify([],[],True)[2]['free_fraction'],0.)
        with self.assertRaises(ValueError):FreeSpacePrior((0,0,0),(1,1,0))
        with self.assertRaises(ValueError):FreeSpacePrior((0,0,0),(1,1,1),frame='camera')


if __name__=='__main__':unittest.main()
