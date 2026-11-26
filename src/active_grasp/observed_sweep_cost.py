"""Optional soft score for an open hand approaching through observed surfaces.

Only a measured scene cloud and the known robot collision meshes are used.
There is no map of hidden surfaces, unknown-space veto, full-arm check, or hard
candidate rejection. The existing known-table soft score remains separate.
"""
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from numba import njit
from scipy.spatial import ConvexHull
from scipy.spatial.transform import Rotation
import trimesh
import yaml
from .graspgen_geometry import to_vgn_pose, author_postprocessed_pose


@njit(cache=True)
def swept_point_counts(points, poses, equations, offsets, bounds, approach_offsets):
    counts = np.zeros(len(poses), dtype=np.int64)
    # Exact broad phase for the union of the sampled hand positions. Keep the
    # original convex half-space checks below: this changes neither the sampled
    # approach nor its collision tolerance. A small outward rounding guard
    # prevents a boundary point from being lost by this extra rejection step.
    lo_x = np.min(bounds[:, 0, 0]) - 1e-12
    hi_x = np.max(bounds[:, 1, 0]) + 1e-12
    lo_y = np.min(bounds[:, 0, 1]) - 1e-12
    hi_y = np.max(bounds[:, 1, 1]) + 1e-12
    lo_z = np.min(bounds[:, 0, 2]) - np.max(approach_offsets) - 1e-12
    hi_z = np.max(bounds[:, 1, 2]) - np.min(approach_offsets) + 1e-12
    for k in range(len(poses)):
        for p in points:
            # Avoid allocating a three-element array for every point/pose pair.
            dx = p[0] - poses[k, 0, 3]
            dy = p[1] - poses[k, 1, 3]
            dz = p[2] - poses[k, 2, 3]
            x = dx*poses[k, 0, 0] + dy*poses[k, 1, 0] + dz*poses[k, 2, 0]
            y = dx*poses[k, 0, 1] + dy*poses[k, 1, 1] + dz*poses[k, 2, 1]
            z = dx*poses[k, 0, 2] + dy*poses[k, 1, 2] + dz*poses[k, 2, 2]
            if x < lo_x or x > hi_x or y < lo_y or y > hi_y or z < lo_z or z > hi_z:
                continue
            hit = False
            for shift in approach_offsets:
                if hit:
                    break
                zz = z + shift
                for body in range(len(bounds)):
                    lo, hi = bounds[body, 0], bounds[body, 1]
                    if x < lo[0] or x > hi[0] or y < lo[1] or y > hi[1] or zz < lo[2] or zz > hi[2]:
                        continue
                    inside = True
                    for j in range(offsets[body], offsets[body+1]):
                        e = equations[j]
                        if e[0]*x + e[1]*y + e[2]*zz + e[3] > 0.:
                            inside = False
                            break
                    if inside:
                        hit = True
                        break
            if hit:
                counts[k] += 1
    return counts


class ObservedHandSweepCost:
    """Observe-only occupancy of the existing open-hand approach, in metres."""
    def __init__(self, mesh_root=None):
        root = Path(mesh_root) if mesh_root else Path(__file__).resolve().parents[2]/'assets/franka/meshes/collision'
        palm = np.asarray(trimesh.load(root/'hand.obj', process=False).vertices)
        finger = np.asarray(trimesh.load(root/'finger.obj', process=False).vertices)
        pieces = [palm, finger+[0., .04, .0584],
                  finger*np.array([-1., -1., 1.])+[0., -.04, .0584]]
        equations = [ConvexHull(p).equations for p in pieces]
        self.equations = np.concatenate(equations)
        self.offsets = np.r_[0, np.cumsum([len(e) for e in equations])]
        self.bounds = np.asarray([[p.min(axis=0), p.max(axis=0)] for p in pieces])
        self.approach_offsets = np.linspace(0., .06, 7)
        repo = Path(__file__).resolve().parents[2]
        offset = yaml.safe_load((repo/'cfg/active_grasp.yaml').read_text())['grasp_controller']['ee_grasp_offset']
        ee_grasp = np.eye(4)
        ee_grasp[:3,:3] = Rotation.from_quat(offset[:4]).as_matrix()
        ee_grasp[:3,3] = offset[4:]
        joint = ET.parse(repo/'assets/franka/panda_arm_hand.urdf').getroot().find("joint[@name='panda_hand_joint']/origin")
        ee_hand = np.eye(4)
        ee_hand[:3,:3] = Rotation.from_euler('xyz', np.fromstring(joint.get('rpy'), sep=' ')).as_matrix()
        ee_hand[:3,3] = np.fromstring(joint.get('xyz'), sep=' ')
        self.grasp_hand = np.linalg.inv(ee_grasp) @ ee_hand

    def evaluate(self, points, generator_poses):
        poses = []
        for pose in generator_poses:
            hand = author_postprocessed_pose(to_vgn_pose(pose)) @ self.grasp_hand
            poses.append(hand)
        poses = np.asarray(poses, dtype=np.float64).reshape(-1, 4, 4)
        points = np.asarray(points, dtype=np.float64).reshape(-1, 3)
        counts = swept_point_counts(points, poses, self.equations, self.offsets,
                                    self.bounds, self.approach_offsets)
        # Five distinct occupied 7.5mm scene samples give 63% of the penalty.
        return 1.-np.exp(-counts/5.), counts

    def warmup(self):
        self.evaluate(np.array([[10., 10., 10.]]), np.eye(4)[None])
