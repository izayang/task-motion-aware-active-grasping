"""Execution-only extension; author NBV, VGN, search and stopping are inherited.

No simulator state is read here. Target hulls are conservatively identified from
observed mesh vertices and the same target AABB provided to the author policy.
"""
import copy
import numpy as np
import rospy
from actionlib_msgs.msg import GoalStatus
from moveit_msgs.msg import (PlanningScene, PlanningSceneComponents,
                            AllowedCollisionEntry, AttachedCollisionObject, CollisionObject)
from moveit_msgs.srv import ApplyPlanningScene, GetPlanningScene
from robot_helpers.ros.conversions import to_pose_msg
from robot_helpers.ros.moveit import create_collision_object_from_mesh
from robot_helpers.spatial import Transform
from .controller import GraspController


def target_hull(vertices, bbox, padding):
    """All vertices must be within the padded target box; center within the box.

    A hull spanning target and obstacle is NOT granted a contact exception.
    """
    points=np.asarray(vertices)
    return bool(len(points)>=4 and np.logical_and(points>=bbox.min-padding,
                   points<=bbox.max+padding).all() and bbox.is_inside(points.mean(axis=0)))


def allow_pairs(acm, pairs):
    result=copy.deepcopy(acm)
    names=list(result.entry_names)
    defaults=dict(zip(result.default_entry_names,result.default_entry_values))
    def inherited(a,b):
        # Adding an object must materialize the original default semantics.
        # In particular Franka's *_sc proxies have default=True for world
        # objects; explicit False would accidentally enable proxy collisions.
        values=[defaults[n] for n in (a,b) if n in defaults]
        return all(values) if values else False
    for a,b in pairs:
        for name in (a,b):
            if name not in names:
                for old,row in zip(names,result.entry_values):
                    row.enabled=list(row.enabled)+[inherited(old,name)]
                names.append(name)
                result.entry_values.append(AllowedCollisionEntry(
                    enabled=[inherited(name,other) for other in names]))
    result.entry_names=names
    for a,b in pairs:
        i,j=names.index(a),names.index(b)
        result.entry_values[i].enabled[j]=True
        result.entry_values[j].enabled[i]=True
    return result


class CheckedGraspController(GraspController):
    def __init__(self,policy):
        self.execution_mode='original'
        self.executor_log={}
        super().__init__(policy)
        rospy.wait_for_service('/apply_planning_scene',timeout=60)
        rospy.wait_for_service('/get_planning_scene',timeout=60)
        self.apply_scene=rospy.ServiceProxy('/apply_planning_scene',ApplyPlanningScene)
        self.get_scene=rospy.ServiceProxy('/get_planning_scene',GetPlanningScene)

    def execute_grasp(self,grasp):
        if self.execution_mode=='original':return super().execute_grasp(grasp)
        return self.execute_checked_grasp(grasp)

    def add_collision_mesh(self,name,mesh):
        if self.execution_mode=='original':return super().add_collision_mesh(name,mesh)
        obj=create_collision_object_from_mesh(name,self.base_frame,Transform.identity(),mesh)
        self.observed_objects.append(obj)
        is_target=not (name=='support' or name.startswith('support_')) and target_hull(mesh.vertices,self.policy.bbox,
                                                self.policy.tsdf.voxel_size)
        self.executor_log['meshes'].append(dict(name=name,vertices=len(mesh.vertices),
            classification='target' if is_target else 'protected_environment'))
        if is_target:self.target_names.append(name)

    def _apply(self,scene):
        if not self.apply_scene(scene).success:raise RuntimeError('Planning scene update rejected')

    def _set_acm(self,acm):
        scene=PlanningScene(is_diff=True);scene.allowed_collision_matrix=acm
        self._apply(scene)

    def _state_after(self,trajectory):
        state=self.moveit.robot.get_current_state()
        positions=dict(zip(state.joint_state.name,state.joint_state.position))
        positions.update(zip(trajectory.joint_trajectory.joint_names,
                             trajectory.joint_trajectory.points[-1].positions))
        state.joint_state.position=[positions[n] for n in state.joint_state.name]
        state.joint_state.header.stamp=rospy.Time(0)
        return state

    def cartesian_plan(self,target,start_state,stage):
        group=self.moveit.move_group
        group.set_start_state(start_state)
        trajectory,fraction=group.compute_cartesian_path([to_pose_msg(target)],.01,
                                                         avoid_collisions=True)
        self.executor_log[stage+'_fraction']=float(fraction)
        joints=trajectory.joint_trajectory
        if fraction<1.-1e-6 or not joints.points:
            self.executor_log['cartesian_failure']=dict(stage=stage, cartesian_fraction=float(fraction),
                reason='incomplete_path' if fraction<1.-1e-6 else 'empty_path')
            if joints.points:
                self.executor_log['cartesian_failure']['last_returned_state']=dict(
                    zip(joints.joint_names,joints.points[-1].positions))
            return None
        trajectory=group.retime_trajectory(start_state,trajectory,
            velocity_scaling_factor=.1,acceleration_scaling_factor=.1,
            algorithm='time_optimal_trajectory_generation')
        if not trajectory.joint_trajectory.points:
            self.executor_log['cartesian_failure']=dict(stage=stage,
                cartesian_fraction=float(fraction), reason='empty_retimed_path')
            return None
        return trajectory

    def _attach(self):
        scene=PlanningScene(is_diff=True);scene.robot_state.is_diff=True
        for obj in self.observed_objects:
            if obj.id in self.target_names:
                scene.robot_state.attached_collision_objects.append(AttachedCollisionObject(
                    link_name='panda_hand',object=copy.deepcopy(obj),
                    touch_links=['panda_leftfinger','panda_rightfinger']))
        self._apply(scene)
        self.attached=True

    def _cleanup(self,saved_acm):
        # Restore the collision permissions even on rejection; otherwise a later
        # original-baseline trial could inherit this trial's target exceptions.
        if self.attached:
            scene=PlanningScene(is_diff=True);scene.robot_state.is_diff=True
            for name in self.target_names:
                obj=CollisionObject(id=name,operation=CollisionObject.REMOVE)
                scene.robot_state.attached_collision_objects.append(
                    AttachedCollisionObject(link_name='panda_hand',object=obj))
            self._apply(scene)
        self._set_acm(saved_acm)
        self.moveit.move_group.set_start_state_to_current_state()

    def execute_checked_grasp(self,grasp):
        self.executor_log=dict(meshes=[],target_padding_m=self.policy.tsdf.voxel_size,
                               target_permission_links=['panda_leftfinger','panda_rightfinger'])
        self.observed_objects=[];self.target_names=[];self.attached=False
        saved_acm=self.get_scene(PlanningSceneComponents(
            components=PlanningSceneComponents.ALLOWED_COLLISION_MATRIX)).scene.allowed_collision_matrix
        try:
            self.create_collision_scene()  # Exact author's observed point-cloud hull construction.
            scene=PlanningScene(is_diff=True)
            # Clustering can renumber/merge hulls after another depth frame.
            # An ADD-only diff leaves superseded hulls in the world. In
            # particular a previous target hull then behaves as a static
            # obstacle even after the current target hull is attached.
            incoming={obj.id for obj in self.observed_objects}
            previous=set(self.moveit.scene.get_known_object_names())
            self.executor_log['removed_stale_world_ids']=sorted(previous-incoming)
            scene.world.collision_objects=[
                CollisionObject(id=name,operation=CollisionObject.REMOVE)
                for name in sorted(previous-incoming)]+self.observed_objects
            self._apply(scene)
            self.executor_log['target_names']=list(self.target_names)
            if not self.target_names:return 'target_geometry_unresolved'
            T_base_grasp=self.postprocess(copy.deepcopy(grasp.pose))
            T_base_approach=T_base_grasp*Transform.t_[0,0,-.06]*self.T_grasp_ee
            self.executor_log.update(T_base_grasp=T_base_grasp.as_matrix().tolist(),
                                     T_base_approach=T_base_approach.as_matrix().tolist())
            self.gripper.move(.08)
            if self.gripper._move_client.get_state()!=GoalStatus.SUCCEEDED:
                return 'gripper_open_failed'
            group=self.moveit.move_group
            group.set_start_state_to_current_state()
            success,pregrasp=self.moveit.plan(T_base_approach,.2,.2)
            if not success:return 'no_motion_plan_found'
            # The full approach is checked BEFORE executing the pregrasp motion.
            pairs=[(n,link) for n in self.target_names for link in
                   ['panda_leftfinger','panda_rightfinger']]
            self._set_acm(allow_pairs(saved_acm,pairs))
            approach=self.cartesian_plan(T_base_grasp*self.T_grasp_ee,
                                         self._state_after(pregrasp),'approach')
            if approach is None:return 'approach_path_incomplete'
            if not self.moveit.execute(pregrasp):return 'pregrasp_execution_failed'
            rospy.sleep(.5)
            if not self.moveit.execute(approach):return 'approach_execution_failed'
            rospy.sleep(.5)
            self.gripper.grasp()
            if self.gripper._grasp_client.get_state()!=GoalStatus.SUCCEEDED:
                return 'gripper_close_failed'
            self.executor_log['width_after_close_m']=float(self.gripper.read())
            if self.gripper.read()<=.002:return 'empty_gripper'
            self._attach()  # Observed geometry follows the hand during retreat collision checking.
            retreat_pose=Transform.t_[0,0,.05]*T_base_grasp*self.T_grasp_ee
            retreat=self.cartesian_plan(retreat_pose,self.moveit.robot.get_current_state(),'retreat')
            if retreat is None:return 'retreat_path_incomplete'
            if not self.moveit.execute(retreat):return 'retreat_execution_failed'
            rospy.sleep(1.)
            return 'succeeded' if self.gripper.read()>.002 else 'failed'
        finally:
            self._cleanup(saved_acm)
