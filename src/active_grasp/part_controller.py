"""Synchronized depth, visible labels, and calibrated robot-camera pose."""
import cv_bridge
import message_filters
import numpy as np
import rospy
import time
import copy
from geometry_msgs.msg import PoseStamped
from sensor_msgs.msg import Image
from robot_helpers.ros.conversions import from_pose_msg
from .motion_feedback import MotionCostFeedbackController
from .author_execution import execute_author_grasp


class PartGraspController(MotionCostFeedbackController):
    def select_author_candidate(self):
        if not getattr(self,'author_planning_feedback',False):return super().select_author_candidate()
        candidates=self.eligible_candidates()[:self.author_candidate_limit]
        event=dict(frame=len(self.policy.views),execution_profile='author_prepared',
            candidates=[],result='no_executable_candidate',full_action_preflight=True,
            collision_policy='author local hull pregrasp; cleared Cartesian map')
        self.validation_trace.append(event)
        self.phase_callback('grasp_validation');started=time.monotonic()
        for rank,candidate in enumerate(candidates):
            if time.monotonic()-self.search_start>=self.search_wall_limit:break
            tick=time.monotonic()
            result=execute_author_grasp(self,candidate['grasp'],prepare_only=True)
            ready=isinstance(result,dict)
            event['candidates'].append(dict(rank=rank,quality=candidate['quality'],
                voxel=list(candidate['voxel_index']),pose=candidate['grasp'].pose.as_matrix().tolist(),
                result='ready' if ready else result,wall_s=time.monotonic()-tick,
                executor=copy.deepcopy(self.executor_log),attempts=[],
                feedback='execute' if ready else 'try_other_candidate_then_resume_observation'))
            if ready:
                self.policy.best_grasp=candidate['grasp']
                event.update(result='ready',selected_rank=rank,wall_s=time.monotonic()-started)
                return dict(result,execution_profile='author_prepared',grasp=candidate['grasp'])
            self.blocked_until[self.candidate_key(candidate)]=len(self.policy.views)+12
        event['wall_s']=time.monotonic()-started
        return None

    def init_camera_stream(self):
        self.cv_bridge=cv_bridge.CvBridge();self.sensor_bundle=None
        self.depth_sub=message_filters.Subscriber(self.depth_topic,Image)
        self.parts_sub=message_filters.Subscriber('/camera/visible_parts',Image)
        self.pose_sub=message_filters.Subscriber('/camera/exposure_pose',PoseStamped)
        self.synchronizer=message_filters.TimeSynchronizer([self.depth_sub,self.parts_sub,self.pose_sub],20)
        self.synchronizer.registerCallback(self.part_sensor_cb)

    def part_sensor_cb(self,depth,parts,pose):
        self.sensor_bundle=(depth,parts,pose)
        self.latest_depth_msg=depth

    def get_state(self):
        if self.sensor_bundle is None:raise RuntimeError('No synchronized annotated camera frame')
        msg,parts,pose=self.sensor_bundle
        self.latest_depth_msg=msg
        self.policy.pending_labels=self.cv_bridge.imgmsg_to_cv2(parts).astype(np.uint16)
        img=self.cv_bridge.imgmsg_to_cv2(msg).astype(np.float32)*.001
        q,_=self.arm.get_state()
        return img,from_pose_msg(pose.pose),q
