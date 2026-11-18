"""Bounded planning of complete grasp actions, separate from physical execution.

All candidate trials use one observed scene. Hypothetical attachments use the
planned hand frame, not the current robot pose. Collision-disabled paths are
queried only to diagnose rejection and are never returned for execution.
"""
import copy
import numpy as np
import rospy
from actionlib_msgs.msg import GoalStatus
from moveit_msgs.msg import PlanningScene,PlanningSceneComponents,CollisionObject,AttachedCollisionObject
from std_msgs.msg import Header
from robot_helpers.spatial import Transform,Rotation
from robot_helpers.ros.conversions import to_pose_msg,from_pose_msg
from .checked_executor import allow_pairs
from .corridor_observation import corridor_evidence


class GraspValidation:
    candidate_limit=6
    minimum_corridor_free=.90
    grasp_planning_time=.6

    def corridor_evidence(self, trajectories):
        """Default remains depth-only; experiments can declare other evidence."""
        if self.minimum_corridor_free <= 0.:
            return np.empty((0, 3)), dict(samples=0, free_samples=0,
                free_fraction=0., check_enabled=False,
                criterion='disabled_by_collision_profile; no free-space certification',
                scope='known-geometry path checks remain; unknown-space gate disabled')
        return corridor_evidence(self.policy, trajectories)

    def _scene_snapshot(self):
        return self.get_scene(PlanningSceneComponents(components=1023)).scene

    def _restore_validation_scene(self,saved):
        current=self._scene_snapshot()
        detach=PlanningScene(is_diff=True);detach.robot_state.is_diff=True
        detach.robot_state.attached_collision_objects=[AttachedCollisionObject(link_name=o.link_name,
            object=CollisionObject(id=o.object.id,operation=CollisionObject.REMOVE))
            for o in current.robot_state.attached_collision_objects]
        self._apply(detach)
        current=self._scene_snapshot()
        clear=PlanningScene(is_diff=True)
        clear.world.collision_objects=[CollisionObject(id=o.id,operation=CollisionObject.REMOVE)
                                      for o in current.world.collision_objects]
        self._apply(clear)
        restore=PlanningScene(is_diff=True)
        restore.world=copy.deepcopy(saved.world)
        restore.allowed_collision_matrix=copy.deepcopy(saved.allowed_collision_matrix)
        self._apply(restore)
        self.moveit.move_group.set_start_state_to_current_state()

    def _joint_state(self,base,q,closed_width=None):
        state=copy.deepcopy(base)
        values=dict(zip(state.joint_state.name,state.joint_state.position))
        values.update(zip([f'panda_joint{i+1}' for i in range(7)],q))
        if closed_width is not None:
            values.update(panda_finger_joint1=closed_width/2,panda_finger_joint2=closed_width/2)
        state.joint_state.position=[values[n] for n in state.joint_state.name]
        state.joint_state.header.stamp=rospy.Time(0)
        return state

    def _validity(self,state):
        result=self.state_validity(robot_state=state,group_name='panda_arm')
        return bool(result.valid),[dict(body1=c.contact_body_1,body2=c.contact_body_2,
            depth_m=float(c.depth),position=[c.position.x,c.position.y,c.position.z]) for c in result.contacts]

    def _attach_hypothetical(self,state):
        fk=self.forward_kinematics(Header(frame_id=self.base_frame),['panda_hand'],state)
        if fk.error_code.val!=1:raise RuntimeError('Planned hand FK failed')
        hand=from_pose_msg(fk.pose_stamped[0].pose)
        attached=[]
        for obj in self.observed_objects:
            if obj.id not in self.target_names:continue
            local=copy.deepcopy(obj)
            assert local.header.frame_id==self.base_frame
            local.header.frame_id='panda_hand'
            local.mesh_poses=[to_pose_msg(hand.inv()*from_pose_msg(pose)) for pose in local.mesh_poses]
            attached.append(AttachedCollisionObject(link_name='panda_hand',object=local,
                            touch_links=['panda_leftfinger','panda_rightfinger']))
        scene=PlanningScene(is_diff=True);scene.robot_state.is_diff=True
        scene.robot_state.attached_collision_objects=attached
        self._apply(scene)
        state=copy.deepcopy(state);state.attached_collision_objects=copy.deepcopy(attached)
        return state

    def _diagnose_cartesian_rejection(self,target,start):
        group=self.moveit.move_group;group.set_start_state(start)
        trajectory,fraction=group.compute_cartesian_path([to_pose_msg(target)],.01,avoid_collisions=False)
        contacts=[]
        for point in trajectory.joint_trajectory.points:
            _,found=self._validity(self._joint_state(start,point.positions))
            contacts.extend(found)
            if contacts:break
        return dict(reason='known_collision' if contacts else 'cartesian_ik_or_interpolation_failure',
                    contacts=contacts,unchecked_diagnostic_fraction=float(fraction))

    def prepare_candidate(self,candidate):
        """Try equivalent jaw orientations and distinct pregrasp IK branches."""
        saved=self._scene_snapshot();base=self.moveit.robot.get_current_state()
        values=dict(zip(base.joint_state.name,base.joint_state.position))
        current=np.array([values[f'panda_joint{i+1}'] for i in range(7)])
        seeds=[current,np.array(self.policy.q0),np.array([.5,.4,-.5,-1.8,.4,2.,.5])]
        group=self.moveit.move_group;group.set_planning_time(self.grasp_planning_time)
        grasp=candidate['grasp'];processed=self.postprocess(copy.deepcopy(grasp.pose))
        trials=[];best_unknown=None
        try:
            for variant in (0,1):
                pose=processed*Transform(Rotation.from_euler('z',variant*np.pi),np.zeros(3))
                goal=pose*self.T_grasp_ee
                prepose=pose*Transform.t_[0,0,-.06]*self.T_grasp_ee
                if not any(self.policy.solve_ee_ik(seed,goal) is not None for seed in seeds):
                    trials.append(dict(variant=variant,reason='grasp_ik_unresolved'));continue
                solutions=[]
                for seed in seeds:
                    q=self.policy.solve_ee_ik(seed,prepose)
                    if q is not None and not any(np.linalg.norm(np.array(q)-other)<.05 for other in solutions):
                        solutions.append(np.asarray(q))
                if not solutions:
                    trials.append(dict(variant=variant,reason='pregrasp_ik_unresolved'));continue
                for branch,q in enumerate(solutions):
                    self._restore_validation_scene(saved)
                    check=dict(variant=variant,branch=branch,pregrasp_pose=prepose.as_matrix().tolist())
                    trials.append(check)
                    valid,contacts=self._validity(self._joint_state(base,q))
                    if not valid:
                        check.update(reason='known_collision' if contacts else 'invalid_pregrasp_state',contacts=contacts);continue
                    group.set_start_state(base)
                    success,pre=self.moveit.plan(q.tolist(),.2,.2)
                    if not success:
                        check['reason']='pregrasp_planner_failed';continue
                    pairs=[(name,link) for name in self.target_names for link in ('panda_leftfinger','panda_rightfinger')]
                    self._set_acm(allow_pairs(saved.allowed_collision_matrix,pairs))
                    start=self._state_after(pre)
                    approach=self.cartesian_plan(goal,start,'approach')
                    check['approach_fraction']=self.executor_log.get('approach_fraction')
                    if approach is None:
                        check.update(self._diagnose_cartesian_rejection(goal,start));check['stage']='approach';continue
                    # Preflight lift with a hypothetical grasp-width hand and
                    # observed target attached in the planned hand frame.
                    closed=self._joint_state(self._state_after(approach),approach.joint_trajectory.points[-1].positions,
                                             float(np.clip(grasp.width,.005,.08)))
                    closed=self._attach_hypothetical(closed)
                    liftgoal=Transform.t_[0,0,.05]*goal
                    retreat=self.cartesian_plan(liftgoal,closed,'retreat_preflight')
                    check['retreat_fraction']=self.executor_log.get('retreat_preflight_fraction')
                    if retreat is None:
                        check.update(self._diagnose_cartesian_rejection(liftgoal,closed));check['stage']='retreat';continue
                    unknown,evidence=self.corridor_evidence([pre,approach,retreat])
                    check['corridor']=evidence
                    prepared=dict(grasp=grasp,pose=pose,pre=pre,approach=approach,retreat_preflight=retreat,
                        liftgoal=liftgoal,unknown=unknown,evidence=evidence,scene=saved,variant=variant,
                        start_q=current.tolist(),target_names=list(self.target_names))
                    if evidence['free_fraction']<self.minimum_corridor_free:
                        check['reason']='unknown_corridor'
                        if best_unknown is None or evidence['free_fraction']>best_unknown['evidence']['free_fraction']:
                            best_unknown=prepared
                        continue
                    check['reason']='ready'
                    return prepared,trials
            return best_unknown,trials
        finally:
            self._restore_validation_scene(saved)

    def execute_prepared(self,prepared):
        """Execute accepted plans; recheck lift against actual closed-hand state."""
        self.executor_log.update(target_names=prepared['target_names'],
            T_base_grasp=prepared['pose'].as_matrix().tolist(),validated_variant=prepared['variant'],
            corridor=prepared['evidence'],full_action_preflight=True)
        saved=prepared['scene'];self.attached=False
        try:
            state=self.moveit.robot.get_current_state();values=dict(zip(state.joint_state.name,state.joint_state.position))
            q=np.array([values[f'panda_joint{i+1}'] for i in range(7)])
            if np.max(abs(q-prepared['start_q']))>.015:return 'prepared_start_state_changed'
            self.gripper.move(.08)
            if self.gripper._move_client.get_state()!=GoalStatus.SUCCEEDED:return 'gripper_open_failed'
            if not self.moveit.execute(prepared['pre']):return 'pregrasp_execution_failed'
            pairs=[(name,link) for name in self.target_names for link in ('panda_leftfinger','panda_rightfinger')]
            self._set_acm(allow_pairs(saved.allowed_collision_matrix,pairs))
            if not self.moveit.execute(prepared['approach']):return 'approach_execution_failed'
            rospy.sleep(.5)
            self.gripper.grasp()
            if self.gripper._grasp_client.get_state()!=GoalStatus.SUCCEEDED:return 'gripper_close_failed'
            self.executor_log['width_after_close_m']=float(self.gripper.read())
            if self.gripper.read()<=.002:return 'empty_gripper'
            self._attach();rospy.sleep(.05)
            retreat=self.cartesian_plan(prepared['liftgoal'],self.moveit.robot.get_current_state(),'retreat_actual')
            if retreat is None:return 'retreat_recheck_failed'
            if not self.moveit.execute(retreat):return 'retreat_execution_failed'
            rospy.sleep(1.)
            return 'succeeded' if self.gripper.read()>.002 else 'failed'
        finally:
            self._cleanup(saved.allowed_collision_matrix)
