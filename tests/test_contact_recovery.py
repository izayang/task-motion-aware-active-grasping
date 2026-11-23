"""Frame correctness and task-region preservation for endpoint recovery."""
from types import SimpleNamespace

import numpy as np
from scipy.spatial.transform import Rotation

from active_grasp.contact_recovery import (
    hand_pose_from_endpoint, retain_not_disproven, capture_evidence,
)
from active_grasp.graspgen_geometry import to_vgn_pose, author_postprocessed_pose


def test_actual_hand_conversion_including_author_finger_exchange():
    # Use the configured (rounded) transform, not an idealized quaternion.
    offset = np.eye(4)
    offset[:3, :3] = Rotation.from_quat([0., 0., -.383, .924]).as_matrix()
    offset[:3, 3] = [0., 0., .065]
    grasp_to_ee = np.linalg.inv(offset)
    for yaw in [0., 70., 180., 260.]:
        hand = np.eye(4)
        hand[:3, :3] = Rotation.from_euler('zyx', [yaw, 30., 180.], degrees=True).as_matrix()
        hand[:3, 3] = [.5, .03, .25]
        endpoint = author_postprocessed_pose(to_vgn_pose(hand)) @ grasp_to_ee
        recovered = hand_pose_from_endpoint(endpoint, grasp_to_ee)
        np.testing.assert_allclose(recovered[:3, 3], hand[:3, 3], atol=1e-12)
        np.testing.assert_allclose(recovered[:3, 2], hand[:3, 2], atol=1e-12)
        assert abs(np.dot(recovered[:3, 0], hand[:3, 0])) > 1.-1e-12


def test_current_free_space_removes_old_surface_but_occlusion_keeps_memory():
    intrinsic = SimpleNamespace(fx=100., fy=100., cx=2., cy=2.)
    depth = np.full((5, 5), .5)
    points = np.array([[0., 0., .4], [0., 0., .6], [1., 0., .4], [.008, 0., .4]])
    depth[2, 4] = 0.  # Invalid depth cannot disprove a remembered surface.
    assert retain_not_disproven(points, depth, np.eye(4), intrinsic).tolist() == [False, True, True, True]


def test_actual_capture_can_survive_nominal_pose_error_but_not_wrong_part():
    points = np.array([[-.02, 0., .1], [.02, 0., .1]])
    actual = np.eye(4)
    actual[2, 3] = -.008  # 8 mm short, still within physical pad depth.
    assert capture_evidence(points, [1, 1], actual, [1])['compatible']
    assert not capture_evidence(points, [1, 2], actual, [1])['compatible']
    actual[2, 3] = -.02  # Object now beyond the pad; cannot rescue by tolerance alone.
    assert not capture_evidence(points, [1, 1], actual, [1])['compatible']


def test_unilateral_and_empty_observations_do_not_certify_capture():
    assert not capture_evidence(np.empty((0, 3)), [], np.eye(4), [1])['compatible']
    assert not capture_evidence(np.array([[.01, 0., .1], [.02, 0., .1]]), [1, 1], np.eye(4), [1])['compatible']
