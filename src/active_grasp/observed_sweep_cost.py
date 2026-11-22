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
    for k in range(len(poses)):
        for p in points:
            d = p - poses[k, :3, 3]
            x = d[0]*poses[k, 0, 0] + d[1]*poses[k, 1, 0] + d[2]*poses[k, 2, 0]
            y = d[0]*poses[k, 0, 1] + d[1]*poses[k, 1, 1] + d[2]*poses[k, 2, 1]
            z = d[0]*poses[k, 0, 2] + d[1]*poses[k, 1, 2] + d[2]*poses[k, 2, 2]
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
        hulls = [ConvexHull(p) for p in pieces]
        self.hand_vertices = [p[h.vertices] for p,h in zip(pieces,hulls)]
        equations = [h.equations for h in hulls]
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

    def strict_table_crossing(self, raw_pose, prior):
        """Check each convex open-hand piece over the fixed-orientation strict approach."""
        grasp = author_postprocessed_pose(raw_pose)
        hand = grasp @ self.grasp_hand
        for name, mesh in zip(('panda_hand','panda_leftfinger','panda_rightfinger'),self.hand_vertices):
            world = mesh @ hand[:3,:3].T + hand[:3,3]
            swept = np.concatenate([world - distance*grasp[:3,2] for distance in (.06,.01)])
            # With an entire convex piece inside the calibrated XY footprint,
            # opposite sides of the plane imply a crossing during this sweep.
            if (np.any(swept[:,:2] < prior['xy_min_m']) or np.any(swept[:,:2] > prior['xy_max_m'])):
                continue
            above = swept[:,2] - prior['height_m']
            if above.min() < -.005 and above.max() > .005:
                return dict(link=name, below_mm=float(-1000*above.min()), above_mm=float(1000*above.max()))
        return None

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
