"""Sparse obstacle evidence and full-body collision checks for camera motion."""
import numpy as np
from scipy.spatial import ConvexHull

from active_grasp.camera_safety import CameraSafety, surface_hulls


def test_isolated_and_planar_measured_points_are_not_discarded():
    points=np.array([[.4, 0., .3], [.4, .0075, .3], [.4, .015, .3], [.6, .2, .4]])
    hulls=surface_hulls(points)
    contained=np.zeros(len(points),bool)
    for _,mesh in hulls:
        e=ConvexHull(mesh.vertices).equations
        contained|=(points@e[:,:3].T+e[:,3]<=1e-9).all(axis=1)
    assert contained.all()
    assert len(hulls)==2


def test_guard_checks_arm_link_even_when_camera_is_clear():
    guard=CameraSafety()
    q=np.array([0.,-1.39,0.,-2.36,0.,1.57,.79])
    robot=guard.model.robot
    link,offset,lo,hi,_=next(h for h in robot.hulls if h[0]=='panda_link5')
    tf=robot.transforms(q)[link]@offset
    # Choose the collision mesh's convex-hull vertex centroid: inside link5.
    import trimesh
    from pathlib import Path
    path=Path(__file__).resolve().parents[1]/'assets/franka/meshes/collision/link5.obj'
    local=np.asarray(trimesh.load_mesh(path,process=False).convex_hull.vertices).mean(axis=0)
    point=local@tf[:3,:3].T+tf[:3,3]
    result=guard.check(point[None],q[None])
    assert result['blocked'] and result['link_points']['panda_link5']>0
    assert not guard.check(np.array([[3.,3.,3.]]),q[None])['blocked']


def test_camera_only_stop_requests_hold_measured_joints():
    import importlib.util
    from pathlib import Path
    from types import SimpleNamespace
    path=Path(__file__).resolve().parents[1]/'runtime/feedback/sim_entry.py'
    spec=importlib.util.spec_from_file_location('sim_entry_test',path)
    module=importlib.util.module_from_spec(spec);spec.loader.exec_module(module)
    events=[]
    plugin=SimpleNamespace(
        action_server=SimpleNamespace(is_active=lambda:True,is_preempt_requested=lambda:True,
                                      set_preempted=lambda:events.append('stopped')),
        arm=SimpleNamespace(get_state=lambda:([.1]*7,[0.]*7),
                            set_desired_joint_positions=lambda q:events.append(q)))
    module.cancellable_update(lambda _:events.append('continued'))(plugin)
    assert events==[[.1]*7,'stopped']
