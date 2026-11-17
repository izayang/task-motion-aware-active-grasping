"""Regression checks for missing table geometry and conservative inference."""
import importlib.util
from pathlib import Path
import unittest
import numpy as np

source=Path(__file__).resolve().parents[1]/'src/active_grasp/observed_support.py'
spec=importlib.util.spec_from_file_location('support',source)
module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)


class SupportTests(unittest.TestCase):
    def test_far_clipped_pixels_cannot_create_fictitious_table(self):
        points=np.array([[.4,0,.2],[1.1,.7,.2],[.3,0,.2],[.4,0,.5]])
        mask=module.support_measurement_mask([.5,1.,0.,.4],points,.2)
        np.testing.assert_array_equal(mask,[True,False,False,False])

    def test_remote_table_point_is_blocked_without_infinite_extrapolation(self):
        x,y=np.meshgrid(np.linspace(.2,.8,50),np.linspace(-.3,.3,50))
        table=np.c_[x.ravel(),y.ravel(),np.full(x.size,.2)]
        mesh,log=module.observed_support(table,.2)
        self.assertIsNotNone(mesh)
        eq=np.array(log['hull_equations'])
        inside=lambda p:bool((eq[:,:3]@p+eq[:,3]<=1e-9).all())
        self.assertTrue(inside([.25,.02,.2]))  # Outside the old 0.3m local cube.
        self.assertFalse(inside([.9,.02,.2]))  # Beyond observed table footprint.
        self.assertFalse(inside([.4,.02,.21]))

    def test_object_base_outliers_do_not_raise_support(self):
        rng=np.random.default_rng(12)
        points=np.c_[rng.uniform(.2,.8,3000),rng.uniform(-.3,.3,3000),rng.normal(.2,.001,3000)]
        object_base=np.c_[rng.uniform(.48,.52,100),rng.uniform(-.02,.02,100),rng.normal(.22,.001,100)]
        _,log=module.observed_support(np.r_[points,object_base],.201)
        self.assertTrue(log['available'])
        self.assertAlmostEqual(log['plane_z_coefficients'][2],.2,places=3)

    def test_no_observation_does_not_invent_support(self):
        self.assertIsNone(module.observed_support(np.empty((0,3)),.2)[0])
        p=np.c_[np.linspace(.4,.5,200),np.zeros(200),np.full(200,.2)]
        self.assertIsNone(module.observed_support(p,.2)[0])


if __name__=='__main__':unittest.main()
