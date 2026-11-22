"""Frozen grasp execution controls using archived RGB-D, candidate and physics states.

Run against an isolated MoveIt instance. Bullet truth is used only by this audit.
"""
import argparse
from io import BytesIO
import json
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import open3d as o3d
import pybullet as bullet
import rospy
import trimesh
import yaml
from moveit_msgs.msg import CollisionObject, PlanningScene, PlanningSceneComponents, PlanningSceneWorld, RobotState
from moveit_msgs.srv import ApplyPlanningScene, GetCartesianPath, GetCartesianPathRequest, GetPlanningScene, GetStateValidity
from sensor_msgs.msg import JointState
from scipy.spatial import ConvexHull
from shape_msgs.msg import SolidPrimitive
from std_msgs.msg import Header
from robot_helpers.ros.conversions import to_pose_msg
from robot_helpers.ros.moveit import MoveItClient, create_collision_object_from_mesh
from robot_helpers.spatial import Transform
from trimesh.voxel.ops import multibox
from vgn.perception import UniformTSDFVolume

from active_grasp.arm_configurations import ArmConfigurations
from active_grasp.bbox import AABBox
from active_grasp.checked_executor import allow_pairs, target_hull
from active_grasp.controller import GraspController
from active_grasp.expanded_map import ExpandedMapController, ExpandedMapNBV, RobotSelfMask, fuse_world_depth
from active_grasp.observed_execution import FINGERS, PLANNING_SCENE_COMPONENTS
from active_grasp.observed_support import support_measurement_mask
from active_grasp.part_task import ObservedPartMap


ROOT = Path(__file__).resolve().parents[2]
FRAME = 'panda_link0'
ARM = 'panda_arm'
EEF = 'panda_link8'
ARM_JOINTS = [f'panda_joint{i}' for i in range(1, 8)]
NAMES = ARM_JOINTS + ['panda_finger_joint1', 'panda_finger_joint2']
TARGET = 'target_visible_surface'
URDF = ROOT/'assets/franka/panda_arm_hand.urdf'


def rebuild(run, row, event):
    bbox = AABBox(*[np.asarray(row['audit'][key]) for key in ('bbox_min','bbox_max')])
    policy = object.__new__(ExpandedMapNBV)
    policy.bbox = bbox
    policy.tsdf, policy.world_tsdf = UniformTSDFVolume(.3, 40), UniformTSDFVolume(.6, 80)
    policy.world_origin = np.r_[bbox.center[:2]-.3, bbox.min[2]-.05]
    policy.T_base_task = Transform.from_translation(np.r_[bbox.center[:2]-.15, bbox.min[2]-.05])
    policy.support_points = np.empty((0,3))
    robot = RobotSelfMask(ROOT/'assets/franka/panda_arm_hand.urdf')
    saved = np.load(run/f'observations_{row["global_trial"]:02d}.npz')
    fx, fy, cx, cy, w, h = saved['intrinsic']
    intr = SimpleNamespace(fx=fx, fy=fy, cx=cx, cy=cy, width=int(w), height=int(h))
    v, u = np.indices((int(h), int(w)))
    rays = np.stack([(u-cx)/fx, (v-cy)/fy, np.ones_like(u)], axis=-1)
    part_memory = ObservedPartMap()
    for img, pose, q, parts in zip(*(saved[k][:event['frame']] for k in ('depths','poses','joints','labels')),strict=True):
        part_memory.integrate(img,parts,pose,intr)
        x = Transform.from_matrix(pose)
        policy.tsdf.integrate(img, intr, x.inv()*policy.T_base_task)
        points, _ = fuse_world_depth(policy.world_tsdf, policy.world_origin, rays, img, x, q, intr, robot)
        support = points[support_measurement_mask(img, points, bbox.min[2])]

        support = support[~robot.mask(support, q)]
        cloud = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(np.r_[policy.support_points, support]))
        policy.support_points = np.asarray(cloud.voxel_down_sample(.0075).points).copy()
    policy.map_times, policy.self_removed = [], []
    controller = object.__new__(ExpandedMapController)
    controller.policy, controller.map_mode = policy, 'extended'
    controller.executor_log = {}
    expected = {item['name']: (item['vertices'],item['classification']) for item in event['map']['meshes']}
    fallback = [], {}, -1
    for seed in range(25):
        o3d.utility.random.seed(seed)
        meshes = {}
        controller.add_collision_mesh = lambda name, mesh: meshes.update({name: mesh})
        controller.create_collision_scene()
        actual = {name: (len(mesh.vertices), 'target' if (not name.startswith('support')
                  and target_hull(mesh.vertices, bbox, policy.tsdf.voxel_size)) else 'protected_environment')
                  for name, mesh in meshes.items()}
        same = sum(expected.get(name)==value for name,value in actual.items())
        if same > fallback[2]:
            fallback = (list(meshes.items()), actual, same)
        if actual == expected:
            return list(meshes.items()), True, actual, part_memory.points
    return fallback[0], False, fallback[1], part_memory.points

def read_scene(path):
    return PlanningScene().deserialize(Path(path).read_bytes())


def mesh_object(name, mesh):
    return create_collision_object_from_mesh(name, FRAME, Transform.identity(), mesh)


def support_mesh(fit, padding):
    vertices = np.array(fit['vertices'], dtype=float)
    plane = np.array(fit['plane_z_coefficients'])
    fitted_z = vertices[:, :2] @ plane[:2] + plane[2]
    top = np.isclose(vertices[:, 2] - fitted_z, fit['top_padding_m'])
    vertices[top, 2] = fitted_z[top] + padding
    return trimesh.Trimesh(vertices=vertices, faces=ConvexHull(vertices).simplices, process=False)


def replacement_evidence(coarse, fit, pitch):
    plane = np.array(fit['plane_z_coefficients'])
    vertices = np.asarray(coarse.vertices)
    z = vertices[:, :2] @ plane[:2] + plane[2]
    offset = np.abs(vertices[:, 2] - z)
    hull = np.asarray(fit['hull_equations'])
    gaps = np.c_[vertices[:, :2], z] @ hull[:, :3].T + hull[:, 3]
    return dict(overhang_mm=float(max(0, gaps.max()) * 1000), overhang_limit_mm=pitch * 1000,
                offset_p95_mm=float(np.quantile(offset, .95) * 1000), offset_p95_limit_mm=2*pitch*1000,
                offset_max_mm=float(offset.max() * 1000), offset_max_limit_mm=3*pitch*1000)


def state(q, fingers=(.04, .04)):
    return RobotState(joint_state=JointState(name=NAMES, position=[*q, *fingers]), is_diff=True)


def dense_path(points):
    yield points[0]
    for a, b in zip(points, points[1:]):
        a, b = np.asarray(a), np.asarray(b)
        n = max(1, int(np.ceil(np.max(np.abs(b-a)) / .005)))
        for i in range(1, n+1):
            yield a + (b-a) * (i/n)


class Replay:
    def __init__(self):
        for service in ('/apply_planning_scene', '/get_planning_scene', '/compute_cartesian_path', '/check_state_validity'):
            rospy.wait_for_service(service, timeout=40)
        self.apply = rospy.ServiceProxy('/apply_planning_scene', ApplyPlanningScene)
        self.get = rospy.ServiceProxy('/get_planning_scene', GetPlanningScene)
        self.cartesian = rospy.ServiceProxy('/compute_cartesian_path', GetCartesianPath)
        self.valid = rospy.ServiceProxy('/check_state_validity', GetStateValidity)
        self.original = self.snapshot()
        self.acm = self.original.allowed_collision_matrix
        self.contact_acm = allow_pairs(self.acm, [(TARGET, finger) for finger in FINGERS])
        self.offset = Transform.from_list(rospy.get_param('/grasp_controller/ee_grasp_offset')).inv()
        self.moveit = MoveItClient(ARM)
        self.robot = bullet.loadURDF(str(URDF), useFixedBase=True)
        self.joints = {bullet.getJointInfo(self.robot, i)[1].decode(): i
                       for i in range(bullet.getNumJoints(self.robot))}
        self.links = {bullet.getJointInfo(self.robot, i)[12].decode(): i
                      for i in range(bullet.getNumJoints(self.robot))}

    def snapshot(self):
        return self.get(PlanningSceneComponents(components=PLANNING_SCENE_COMPONENTS)).scene

    def update(self, scene):
        if not self.apply(scene).success:
            raise RuntimeError('MoveIt rejected replay scene')

    def world(self, objects, acm):
        current = self.snapshot()
        diff = PlanningScene(is_diff=True, allowed_collision_matrix=acm)
        diff.world.collision_objects = [
            CollisionObject(id=o.id, operation=CollisionObject.REMOVE)
            for o in current.world.collision_objects
        ] + objects
        self.update(diff)

    def set_acm(self, acm):
        self.update(PlanningScene(is_diff=True, allowed_collision_matrix=acm))

    def check(self, robot_state):
        v = self.valid(robot_state=robot_state, group_name=ARM)
        return dict(valid=v.valid, contacts=[dict(pair=[c.contact_body_1, c.contact_body_2],
            depth_mm=float(c.depth*1000), xyz_m=[c.position.x, c.position.y, c.position.z])
            for c in v.contacts])

    def cart(self, q, goal, collision=True, fingers=(.04, .04)):
        request = GetCartesianPathRequest(header=Header(frame_id=FRAME), start_state=state(q, fingers),
            group_name=ARM, link_name=EEF, waypoints=[to_pose_msg(goal)], max_step=.01,
            avoid_collisions=collision)
        result = self.cartesian(request)
        return result.fraction, [list(p.positions) for p in result.solution.joint_trajectory.points]

    def set_bullet(self, q, fingers):
        for name, position in zip(NAMES, [*q, *fingers]):
            bullet.resetJointState(self.robot, self.joints[name], position)

    def table_clearance(self, q_path, table, fingers=(.04, .04)):
        best = None
        for sample, q in enumerate(dense_path(q_path)):
            self.set_bullet(q, fingers)
            points = [p for p in bullet.getClosestPoints(self.robot, table, distance=.10)
                      if p[3] >= 0]
            if not points:
                continue
            closest = min(points, key=lambda p: p[8])
            if best is None or closest[8]*1000 < best['distance_mm']:
                best = dict(distance_mm=closest[8]*1000, sample=sample,
                            link=bullet.getJointInfo(self.robot, closest[3])[12].decode(),
                            q=list(q))
        return best

    def target(self, candidate):
        return GraspController.postprocess(None, Transform.from_matrix(np.asarray(candidate['pose']))) * self.offset

    def ingress(self, candidate, pre, table):
        target = self.target(candidate)
        bad = next((dict(q=list(q), **result) for q in dense_path(pre)
                    if not (result := self.check(state(q)))['valid']), None)
        if bad:
            return dict(passed=False, stage='pregrasp', first_invalid_state=bad,
                        bullet_table_minimum=self.table_clearance(pre, table))
        points = list(pre)
        for stage, goal, acm in (
            ('approach', target * Transform.t_[0, 0, -.01], self.acm),
            ('approach_terminal', target, self.contact_acm),
        ):
            self.set_acm(acm)
            fraction, path = self.cart(points[-1], goal)
            if fraction < 1-1e-6 or not path:
                probe_fraction, probe = self.cart(points[-1], goal, collision=False)
                bad = next((dict(q=q, **result) for q in probe
                            if not (result := self.check(state(q)))['valid']), None)
                return dict(passed=False, stage=stage, fraction=fraction, probe_fraction=probe_fraction,
                            first_invalid_state=bad, bullet_table_minimum=self.table_clearance(points+probe, table))
            points.extend(path)
        return dict(passed=True, stage='approach_terminal', fraction=1.,
                    bullet_table_minimum=self.table_clearance(points, table), terminal_q=points[-1])

    def retreat(self, candidate, q, table):
        world = PlanningSceneWorld(collision_objects=[CollisionObject(id=TARGET, operation=CollisionObject.REMOVE)])
        self.update(PlanningScene(is_diff=True, world=world, allowed_collision_matrix=self.acm))
        width = candidate.get('grasp_width_m')
        widths = [float(np.clip(width, .005, .08))] if width is not None else [.005, .02, .04, .06, .08]
        checks = []
        for value in widths:
            fingers = (value/2, value/2)
            goal = Transform.t_[0, 0, .05] * self.target(candidate)
            fraction, path = self.cart(q, goal, fingers=fingers)
            valid = bool(path) and all(self.check(state(positions, fingers))['valid']
                                       for positions in dense_path(path))
            checks.append(dict(width_m=value, fraction=fraction, passed=fraction >= 1-1e-6 and valid,
                               bullet_table_minimum=self.table_clearance(path or [q], table, fingers)))
        return dict(used_logged_width=width is not None, checks=checks)

def install_reconstruction(replay, event, rebuilt, points, coarse, padding):
    table_log = event['map']['execution_support']
    fit = table_log['fit']
    ids = set(event['candidates'][0]['executor']['planning_stages']['pregrasp']['world_ids'])
    ids -= {'support', 'support_extended', 'support_observed_fit', TARGET}
    objects = [mesh_object(name, mesh) for name, mesh in rebuilt if name in ids]
    if coarse:
        hull = next(mesh for name, mesh in rebuilt if name == 'support')
        objects.append(mesh_object('support', hull))
    objects.append(mesh_object(table_log['geometry_id'], support_mesh(fit, padding/1000)))
    pitch = event['map']['target_surface']['voxel_m']
    centers = np.unique(np.rint(points/pitch).astype(int), axis=0) * pitch
    objects.append(mesh_object(TARGET, multibox(centers, pitch, remove_internal_faces=True)))
    replay.world(objects, replay.acm)


def table_trials(replay, run, rows, report):
    for number in (72, 69, 44, 41, 21, 23):
        row = rows[number]
        event = row['validation_trace'][-1]
        rebuilt, matched, _, points = rebuild(run, row, event)
        info = event['map']['execution_support']
        coarse = next((mesh for name, mesh in rebuilt if name == 'support'), None)
        result = dict(trial=number, case=row['case_id'], method=row['method'],
                      matched_mesh_counts=matched, archived_replacement=info['replaced_local_hull'],
                      replacement_geometry=replacement_evidence(coarse, info['fit'], .0075)
                      if coarse is not None else None, variants=[])
        report['table'].append(result)
        config = yaml.safe_load(Path(row['config']).read_text())
        table = bullet.loadURDF(str(ROOT/'assets/plane/model.urdf'), config['center'], globalScaling=.3)
        layouts = (True, False) if row['case_id'] == 53 else (False,)
        for keep_coarse in layouts:
            for pad in (3., 2., 1., .5, 0.):
                variant = dict(keep_coarse=keep_coarse, top_padding_mm=pad, candidates=[])
                result['variants'].append(variant)
                for candidate in event['candidates']:
                    log = candidate['executor']
                    planned = log.get('planned_trajectories', {})
                    if 'pregrasp' not in planned:
                        continue
                    install_reconstruction(replay, event, rebuilt, points, keep_coarse, pad)
                    pre = [p['q'] for p in planned['pregrasp']['points']]
                    outcome = replay.ingress(candidate, pre, table)
                    outcome.update(rank=candidate['rank'], track_id=candidate['track_id'],
                                   archived_result=candidate['result'])
                    if outcome['passed']:
                        outcome['retreat'] = replay.retreat(candidate, outcome['terminal_q'], table)
                    variant['candidates'].append(outcome)
                print(number, keep_coarse, pad, [(r['rank'], r['stage'], r['passed'],
                    round(r['bullet_table_minimum']['distance_mm'], 3) if r['bullet_table_minimum'] else None)
                    for r in variant['candidates']], flush=True)
        if number == 41:
            report['alternative_ik'] = alternate_branch(replay, row, event, rebuilt, points, table)
        bullet.removeBody(table)


def alternate_branch(replay, row, event, rebuilt, points, table):
    candidate = event['candidates'][0]
    pre = candidate['executor']['planned_trajectories']['pregrasp']['points']
    primary = [p['q'] for p in pre]
    keep_coarse = not event['map']['execution_support']['replaced_local_hull']
    install_reconstruction(replay, event, rebuilt, points, keep_coarse, 3.)
    outcome = replay.ingress(candidate, primary, table)
    model = ArmConfigurations(RobotSelfMask(URDF, padding=0.))
    goal = replay.target(candidate) * Transform.t_[0, 0, -.06]
    branches = model.sample(goal, primary[-1], time.monotonic() + .5)
    report = dict(trial=row['global_trial'], track_id=candidate['track_id'], primary=outcome, alternatives=[])
    for branch in branches:
        install_reconstruction(replay, event, rebuilt, points, keep_coarse, 3.)
        group = replay.moveit.move_group
        group.set_start_state(state(primary[0]))
        group.set_planning_time(.5)
        planner = candidate['executor'].get('planner_id')
        if planner:
            group.set_planner_id(planner)
        planned, plan = replay.moveit.plan(branch['q'], .2, .2)
        positions = [list(p.positions) for p in plan.joint_trajectory.points]
        compare = dict(seed_sign=branch['seed_sign'], distance_rad=branch['joint_distance'],
                       planned_pregrasp=planned, error_code=replay.moveit.last_plan_error_code)
        if planned and positions:
            compare['ingress'] = replay.ingress(candidate, positions, table)
            if compare['ingress']['passed']:
                compare['ingress']['retreat'] = replay.retreat(candidate, compare['ingress']['terminal_q'], table)
        report['alternatives'].append(compare)
        print('alternative IK', compare, flush=True)
    return report


def contact_trial(replay, run, row, exact_scene=None):
    from geometry_msgs.msg import Pose, Point, Quaternion

    event = next(e for e in reversed(row['validation_trace']) if e['result'] == 'ready')
    number = row['global_trial']
    recording = next(x for x in json.loads((run/'state_recordings.json').read_text()) if x['trial']+1 == number)
    timestamps = {entry['stage']: entry['epoch_s'] for entry in row['executor']['execution_events']}
    t0, t1 = timestamps['approach_terminal_start'], timestamps.get('approach_terminal_end', float('inf'))
    finding = None
    with (run/recording['physics_file']).open() as stream:
        for frame in map(json.loads, stream):
            if not t0 <= frame['epoch_s'] <= t1:
                continue
            for contact in frame['contacts']:
                for robot, world in (('a', 'b'), ('b', 'a')):
                    uid = contact['body_'+world]
                    if (contact['body_'+robot] == frame['robot_uid']
                            and contact['link_'+robot] == replay.links['panda_link5']
                            and uid in frame['object_uids'] and uid != frame['target_uid']):
                        finding = dict(stage='approach_terminal', body='occluder', bullet_body_id=uid,
                                       robot_link='panda_link5', xyz_m=contact['point_'+world],
                                       physics_step=frame['step'])
                        break
                if finding is not None:
                    break
            if finding is not None:
                break
    if finding is None:
        return dict(trial=number, compared=False, reason='link5_occluder_contact_not_reproduced')
    index = frame['object_uids'].index(finding['bullet_body_id'])
    position, orientation = frame['objects'][index]
    config = yaml.safe_load(Path(row['config']).read_text())['objects'][index]
    occluder_urdf = Path(config['object_id'])/'model.urdf'
    occluder = bullet.loadURDF(str(occluder_urdf), position, orientation, globalScaling=config['scale'])
    info, = bullet.getCollisionShapeData(occluder, -1)
    if info[2] != bullet.GEOM_BOX or not np.allclose(info[5], (0, 0, 0)) or not np.allclose(info[6], (0,0,0,1)):
        raise ValueError('The control expects the archived centered occluder box')
    q, fingers = frame['joints'][:7], frame['joints'][9:11]
    replay.set_bullet(q, fingers)
    distance = min(p[8] for p in bullet.getClosestPoints(replay.robot, occluder, .02,
                   linkIndexA=replay.links['panda_link5']))
    if exact_scene:
        replay.update(read_scene(exact_scene))
        matched = None
    else:
        rebuilt, matched, _, points = rebuild(run, row, event)
        keep = not event['map']['execution_support']['replaced_local_hull']
        install_reconstruction(replay, event, rebuilt, points, keep, 3.)
        replay.set_acm(replay.contact_acm)
    snap = replay.snapshot()
    original = replay.check(state(q, fingers))
    contact = np.asarray([finding['xyz_m']])
    candidates = []
    for obj in snap.world.collision_objects:
        if not obj.meshes or obj.id == TARGET or obj.id.startswith('support'):
            continue
        for mesh, pose in zip(obj.meshes, obj.mesh_poses):
            tf = Transform.from_list([pose.orientation.x, pose.orientation.y, pose.orientation.z,
                pose.orientation.w, pose.position.x, pose.position.y, pose.position.z]).as_matrix()
            m = trimesh.Trimesh(vertices=[(v.x,v.y,v.z) for v in mesh.vertices],
                                 faces=[t.vertex_indices for t in mesh.triangles], process=False)
            m.apply_transform(tf)
            object_tf = getattr(obj, 'pose', None)
            if object_tf is not None:
                rot, pos = object_tf.orientation, object_tf.position
                if abs(rot.x)+abs(rot.y)+abs(rot.z)+abs(rot.w) > 0:
                    m.apply_transform(Transform.from_list([rot.x, rot.y, rot.z, rot.w, pos.x,pos.y,pos.z]).as_matrix())
            _, d, _ = trimesh.proximity.closest_point_naive(m, contact)
            candidates.append((float(d[0]), obj.id))
    nearest, reconstructed = min(candidates)
    result = dict(trial=number, compared=True, source='original_snapshot' if exact_scene else 'rebuilt_scene',
                  matched_mesh_counts=matched, contact_frame=finding, bullet_distance_mm=distance*1000,
                  original=original, swapped_object=reconstructed, nearest_point_distance_mm=nearest*1000,
                  swaps=[])
    for margin in (0., 1., 2.):
        primitive = SolidPrimitive(type=SolidPrimitive.BOX, dimensions=[v+2*margin/1000 for v in info[3]])
        physical = CollisionObject(header=Header(frame_id=FRAME), id=reconstructed,
            primitives=[primitive], primitive_poses=[Pose(position=Point(*position), orientation=Quaternion(*orientation))],
            operation=CollisionObject.ADD)
        replay.update(PlanningScene(is_diff=True, world=PlanningSceneWorld(collision_objects=[
            CollisionObject(id=reconstructed, operation=CollisionObject.REMOVE), physical])))
        result['swaps'].append(dict(physical_box_margin_mm=margin, **replay.check(state(q, fingers))))
    bullet.removeBody(occluder)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('archive', type=Path)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--contact-run', type=Path)
    parser.add_argument('--contact-trial', type=int, default=38)
    parser.add_argument('--contact-only', action='store_true')
    parser.add_argument('--comparison-scene', type=Path, action='append', default=[],
                        help='Test the measured contact against a snapshot from a separate rerun')
    args = parser.parse_args()
    import moveit_commander
    moveit_commander.roscpp_initialize([])
    rospy.init_node('execution_collision_controls', anonymous=True)
    bullet.connect(bullet.DIRECT)
    replay = Replay()
    rows = {r['global_trial']: r for r in json.loads((args.archive/'trial_records.json').read_text())}
    report = dict(table=[], alternative_ik=None, contact=None)
    try:
        if not args.contact_only:
            table_trials(replay, args.archive, rows, report)
        run = args.contact_run or args.archive
        if args.contact_run:
            rows = {r['global_trial']: r for r in json.loads((run/'trial_records.json').read_text())}
        row = rows[args.contact_trial]
        snapshots = row['executor'].get('planning_scene_snapshots', {})
        execution = snapshots.get('approach_terminal_execution')
        if 'approach_terminal_start' not in {e['stage'] for e in row['executor'].get('execution_events', [])}:
            report['contact'] = dict(trial=args.contact_trial, compared=False,
                                     reason='execution_did_not_reach_terminal_approach')
        else:
            report['contact'] = contact_trial(replay, run, row, execution)
            planning = snapshots.get('approach_terminal_planning')
            if planning and report['contact']['compared']:
                report['contact_planning_snapshot'] = contact_trial(replay, run, row, planning)
            if args.comparison_scene:
                report['contact_separate_runs'] = []
                for snapshot in args.comparison_scene:
                    comparison = contact_trial(replay, run, row, snapshot)
                    comparison.update(source='snapshot_from_separate_run', snapshot=str(snapshot))
                    report['contact_separate_runs'].append(comparison)
        print(json.dumps({key: value for key, value in report.items() if key.startswith('contact')}), flush=True)
    finally:
        args.output.write_text(json.dumps(report, indent=2)+'\n')
        replay.update(replay.original)
        bullet.disconnect()
        moveit_commander.roscpp_shutdown()


if __name__ == '__main__':
    main()
