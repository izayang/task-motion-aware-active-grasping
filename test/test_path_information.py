"""Path coverage must reward new evidence, not extra samples or invalid paths."""
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch
import numpy as np
import active_grasp
active_grasp.__path__.append(str(Path(__file__).resolve().parents[1]/'src/active_grasp'))
from active_grasp.path_information import (sample_path_points, union_count,
    best_contact_gain, contact_quality, corridor_visibility, bounded_rear_indices)
from active_grasp.path_feedback import PathInformationFeedbackController
from active_grasp.motion_cost import MotionCostConfig
from robot_helpers.spatial import Transform


class PathInformationTests(unittest.TestCase):
    def test_sampling_uses_actual_timed_waypoints_and_keeps_endpoint(self):
        points = [dict(t=t, q=[t]*7) for t in [0, .1, .3, .9, 1.]]
        path = dict(feasible=True, points=points)
        samples = sample_path_points(path, 3)
        self.assertEqual([p['t'] for p in samples], [.3, .9, 1.])
        self.assertTrue(all(any(p is original for original in points) for p in samples))
        self.assertEqual(sample_path_points(dict(path, feasible=False)), [])
        self.assertEqual(sample_path_points(dict(path, checked=False)), [])
        with self.assertRaises(ValueError):
            sample_path_points(dict(feasible=True, points=[dict(t=1), dict(t=.5)]))

    def test_repeated_voxels_and_contacts_do_not_accumulate_credit(self):
        ids = np.array([[1, 2, 3], [3, 2, 1]])
        self.assertEqual(union_count([ids, ids, [[4, 4, 4]]]), 3)
        self.assertAlmostEqual(best_contact_gain([[.8, .1], [.8, .1]], [.2, .2], [.5, .5]), .3)
        self.assertAlmostEqual(best_contact_gain([[.8, .1], [.6, .9]], [.2, .2], [.5, .5]), .65)
        self.assertEqual(best_contact_gain([[.8, .8]], [.9, .9], [.5, .5]), 0.)

    def test_known_occluder_and_camera_fov_block_predicted_information(self):
        intr = dict(fx=10, fy=10, cx=5, cy=5, width=10, height=10)
        points = np.array([[0., 0., .8], [1, 0, .8]])
        normals = np.array([[0., 0., -1.]]*2)
        pose = np.eye(4)
        np.testing.assert_allclose(contact_quality(pose, points, normals, np.empty((0, 3)), intr), [1, 0])
        cloud = np.array([[0., 0., .4]])
        self.assertFalse(corridor_visibility(pose, points, cloud, intr).any())
        self.assertFalse(contact_quality(pose, points, normals, cloud, intr).any())

    def test_transit_view_facing_away_does_not_raycast_unbounded_pixels(self):
        p = SimpleNamespace(downsample=10, intrinsic=SimpleNamespace(fx=100, fy=100,
            cx=50, cy=50, width=100, height=100),
            bbox=SimpleNamespace(corners=np.array([[x, y, -.5] for x in (-1, 1) for y in (-1, 1)])))
        with patch('active_grasp.nbv.raycast') as cast:
            self.assertEqual(len(bounded_rear_indices(p, Transform.identity(), np.zeros((40, 40, 40)))), 0)
            cast.assert_not_called()

    def make_controller(self, samples):
        c = object.__new__(PathInformationFeedbackController)
        c.configure_motion_objective(MotionCostConfig(weight=.25))
        c.information_mode='path';c.path_samples=samples;c.recovery=True;c.unknown_points=np.empty((0, 3))
        views=[Transform.from_translation([0, 0, 0]), Transform.from_translation([.1, 0, 0])]
        paths=[dict(feasible=True, duration_s=1., joint_path_rad=1., points=[
            dict(t=0., q=[0]*7), dict(t=.5, q=[.05]*7), dict(t=1., q=[x]*7)]) for x in [0, .1]]
        cloud=SimpleNamespace(voxel_down_sample=lambda scale:SimpleNamespace(points=np.empty((0, 3))))
        p=SimpleNamespace(task='side', weighted=True, task_weight=.8, downsample=10,
            base_frame='base', cam_frame='cam',
            intrinsic=SimpleNamespace(fx=10, fy=10, cx=5, cy=5, width=10, height=10),
            world_tsdf=SimpleNamespace(get_scene_cloud=lambda:cloud), world_origin=np.zeros(3),
            tsdf=SimpleNamespace(get_grid=lambda:np.zeros((40, 40, 40))),
            self_mask=SimpleNamespace(transforms=lambda q:{'base':np.eye(4),
                'cam':Transform.from_translation([q[0], 0, 0]).as_matrix()}))
        c.policy=p
        field=dict(task_fields={'side':{}},contact_gains={'side':[0., 0.]})
        return c, views, paths, field

    def test_one_sample_is_exact_endpoint_baseline_and_disabled_is_noop(self):
        c, views, paths, field=self.make_controller(1)
        expected=np.array([.5, .5])
        with patch('active_grasp.path_feedback.visible_rear_indices',return_value=np.array([[1, 1, 1]])):
            gains, log=c.information_for_paths(views, paths, expected, np.array([1, 1]), field)
        np.testing.assert_array_equal(gains,expected)
        self.assertFalse(log['choice_changed'])
        c.information_mode='endpoint'
        output, _=c.information_for_paths(None, None, expected, None, None)
        self.assertIs(output, expected)

    def test_midpath_new_coverage_changes_ranking_and_unchecked_path_stays_excluded(self):
        c, views, paths, field=self.make_controller(2)
        with patch('active_grasp.path_feedback.visible_rear_indices',return_value=np.array([[1, 1, 1]])), \
             patch('active_grasp.path_feedback.bounded_rear_indices',side_effect=[np.array([[1, 1, 1]]),np.array([[2, 2, 2]])]):
            gains, log=c.information_for_paths(views, paths, np.array([.5, .5]), np.array([1, 1]), field)
        self.assertEqual(log['endpoint_choice'],0)
        self.assertEqual(log['path_choice'],1)
        self.assertEqual(log['geometry_union_gains'],[1, 2])
        paths[1]['checked']=False
        self.assertEqual(c.rank_planned_views(gains, paths)[1],0)


if __name__=='__main__':unittest.main()
