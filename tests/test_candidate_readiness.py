"""A late candidate can qualify from current geometry without fabricated history."""
import numpy as np
from active_grasp.candidate_readiness import observed_readiness,contact_perturbations
from active_grasp.fast_contact import fast_contact_evidence
from active_grasp.graspgen_geometry import stable_near_best


def example():
    points=np.array([[x,y,z] for x in [-.02,.02] for y in [-.004,0.,.004]
                     for z in [.092,.096,.100]])
    labels=np.ones(len(points),int)
    evidence=fast_contact_evidence(points,labels,np.eye(4)[None],[1])[0]
    return points,labels,dict(pose=np.eye(4),score=.91,history=[.91],evidence=evidence)


def test_one_frame_candidate_with_contact_margin_can_qualify():
    points,labels,row=example()
    check=observed_readiness(points,labels,row,[1])
    assert check['ready'] and check['history_frames']==1
    assert row['history']==[.91]
    candidate=dict(priority=.91,history_stable=False,evidence_ready=check['ready'])
    assert stable_near_best([candidate],.02)==[]
    assert stable_near_best([candidate],.02,allow_evidence_ready=True)==[candidate]


def test_low_quality_or_sparse_or_wrong_part_cannot_bypass_history():
    points,labels,row=example();row['score']=.5
    assert not observed_readiness(points,labels,row,[1])['ready']
    row['score']=.91;row['evidence']['compatible']=False
    assert not observed_readiness(points,labels,row,[1])['ready']
    row['evidence']['compatible']=True
    points=row['evidence']['points'];labels=np.ones(2,int)
    assert not observed_readiness(points,labels,row,[1])['ready']


def test_rotations_preserve_the_contact_center_in_hand_coordinates():
    center=np.array([.001,.002,.096]);pose=np.eye(4)
    poses=contact_perturbations(pose,center)
    for transformed in poses[1::2]:
        np.testing.assert_allclose((center-transformed[:3,3])@transformed[:3,:3],center,atol=1e-12)


def test_known_impossible_hand_goal_cannot_preempt_a_new_feasible_grasp():
    from types import SimpleNamespace
    from active_grasp.candidate_readiness import nominal_table_conflict
    model=SimpleNamespace(palm=np.array([[0.,0.,0.]]),fingers=np.array([[0.,0.,.1]]))
    prior=dict(height_m=.2,xy_min_m=[-.1,-.1],xy_max_m=[.1,.1])
    assert nominal_table_conflict(np.eye(4),model,prior)
    moved=np.eye(4);moved[0,3]=1.
    assert not nominal_table_conflict(moved,model,prior)  # Finite table, not an infinite floor.
    old=dict(priority=.99,history_stable=True,known_endpoint_blocked=True)
    new=dict(priority=.9,history_stable=False,evidence_ready=True)
    assert stable_near_best([old,new],.02,allow_evidence_ready=True)==[new]
