"""A small set of redundant Panda IK solutions for an unchanged hand pose.

Seeds follow the robot Jacobian's null direction, then TRAC-IK projects them
back to the same six-dimensional pose. This is only proposal generation;
MoveIt must still plan and validate each complete action.
"""
from pathlib import Path
import time
import numpy as np
from scipy.spatial.transform import Rotation
from trac_ik_python.trac_ik import IK

NEUTRAL_Q = (0., -.785, 0., -2.356, 0., 1.571, .785)


class ArmConfigurations:
    def __init__(self, robot):
        self.robot = robot
        urdf = Path(__file__).resolve().parents[2]/'assets/franka/panda_arm_hand.urdf'
        self.solver = IK('panda_link0', 'panda_link8', urdf_string=urdf.read_text(),
                         timeout=.006, epsilon=1e-5, solve_type='Distance')
        self.lower, self.upper = map(np.asarray, self.solver.get_joint_limits())

    def pose(self, q):
        return self.robot.transforms(q)['panda_link8']

    def sample(self, goal, reference_q, deadline, limit=2, wide=False):
        if time.monotonic() >= deadline:
            return []
        reference = np.asarray(reference_q, dtype=float)
        original = self.pose(reference)
        columns = []
        for i in range(7):
            q = reference.copy(); q[i] += 1e-5
            moved = self.pose(q)
            columns.append(np.r_[(moved[:3, 3]-original[:3, 3])/1e-5,
                Rotation.from_matrix(moved[:3, :3]@original[:3, :3].T).as_rotvec()/1e-5])
        # Seven arm joints and six end-effector constraints leave a local
        # self-motion direction; nonlinear IK restores the exact target pose.
        _, _, vt = np.linalg.svd(np.asarray(columns).T, full_matrices=True)
        direction = vt[-1]
        target = goal.as_matrix()
        xyz = goal.translation.tolist(); quat = goal.rotation.as_quat().tolist()
        result = []
        steps = (None, 1., -1., 1.8, -1.8) if wide else (1., -1.)
        if wide:
            limit = 4
        for sign in steps:
            if len(result) >= limit or deadline-time.monotonic() < .01:
                break
            seed = (np.array(NEUTRAL_Q) if sign is None else
                    np.clip(reference+sign*direction, self.lower+1e-4, self.upper-1e-4))
            started = time.monotonic()
            solution = self.solver.get_ik(seed.tolist(), *xyz, *quat)
            if solution is None:
                continue
            q = np.asarray(solution)
            if any(np.linalg.norm(q-other) < .12 for other in [reference]+[r['q'] for r in result]):
                continue
            actual = self.pose(q)
            position_error = float(np.linalg.norm(actual[:3, 3]-target[:3, 3]))
            angle_error = float(Rotation.from_matrix(actual[:3, :3]@target[:3, :3].T).magnitude())
            if position_error > .0002 or angle_error > .002:
                continue
            result.append(dict(q=q, seed_sign=sign, joint_distance=float(np.linalg.norm(q-reference)),
                               position_error_m=position_error, angle_error_rad=angle_error,
                               solve_s=time.monotonic()-started))
        return result
