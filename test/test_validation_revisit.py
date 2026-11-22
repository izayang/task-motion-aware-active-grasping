import unittest
from types import SimpleNamespace

import numpy as np
from robot_helpers.spatial import Transform
from active_grasp.validation_revisit import ValidationRevisit, view_separation


class ValidationRevisitTest(unittest.TestCase):
    def test_view_must_differ_from_all_visited_rays_and_positions(self):
        prior = [np.array([.4,0.,0.]),np.array([0.,.4,0.])]
        for point,expected in [([.6,0,0],False),([.39,.01,0],False),([.3,.3,0],True)]:
            self.assertEqual(view_separation(np.array(point),prior,np.zeros(3))['distinct'],expected)

    def test_dispatch_and_provenance(self):
        visit=object.__new__(ValidationRevisit)
        original=np.eye(4)
        visit.next_id,visit.old_poses,visit.failed,visit.log=5,[original],[(1,original,set())],{}
        def candidate(track,x):
            return dict(track_id=track,grasp=SimpleNamespace(pose=Transform.t_[x,0,0]))
        pool=[candidate(1,0), candidate(3,.12), candidate(5,.15), candidate(6,.005)]
        for cloud,expected in [(np.empty((0,3)),[5,3]),
                               (np.array([[0,i*.008,0] for i in range(9)]),[5,3,1,6])]:
            selected=visit.order(pool,cloud)
            self.assertEqual([c['track_id'] for c in selected],expected)
            origin={c['track_id']:c['origin'] for c in visit.log['recheck_pool']}
            self.assertEqual(origin,{1:'prior_rejected',3:'prior_untried',5:'new_pose',6:'near_prior_rejected'})

    def test_endpoint_counts_only_integrated_frames_and_honors_caps(self):
        from time import monotonic
        from unittest.mock import patch
        from active_grasp.validation_revisit import collect_endpoint_frames
        for cap,seconds,expected in [(80,180,12),(5,180,4),(80,0,0)]:
            pose=Transform.identity()
            policy=SimpleNamespace(views=[pose],max_views=cap,memory=SimpleNamespace(window=12))
            controller=SimpleNamespace(policy=policy,search_start=monotonic(),search_wall_limit=seconds,
                                       last_depth_stamp=1,stop_reason=None,phase_callback=lambda _:None)
            calls=[]
            def observe(phase):
                calls.append(phase)
                if len(calls)%2==0:
                    controller.last_depth_stamp+=1
                    policy.views.append(pose)
                    controller.stop_reason='quality_history_stable'
            controller.observe=observe
            visit=SimpleNamespace(log={})
            with patch('rospy.is_shutdown',return_value=False),patch('time.sleep'):
                self.assertEqual(collect_endpoint_frames(controller,visit),expected==12)
            self.assertEqual(visit.log['endpoint_frames'],expected)
            self.assertEqual(len(set(visit.log['endpoint_stamps_ns'])),expected)
