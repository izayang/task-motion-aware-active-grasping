#!/usr/bin/env python3
"""Full author controller with a single experimental configuration factor.

The view policy, VGN, stopping and execution methods are inherited unchanged.
Only the pregrasp OMPL planner ID changes between predeclared paired trials.
"""
import json
import os
from pathlib import Path
import rospy
from active_grasp.controller import GraspController
from active_grasp.policy import make
from active_grasp.srv import Seed
from robot_helpers.ros import tf


def main():
    output=Path(os.environ['BASELINE_OUTPUT'])
    schedule=json.loads((output/'experiment_plan.json').read_text())['trials']
    protocol=json.loads((output/'protocol.json').read_text())
    rospy.init_node('grasp_controller')
    tf.init()
    controller=GraspController(make('nbv'))
    rospy.ServiceProxy('seed',Seed)(protocol['scene_seed'])
    rospy.sleep(2.)
    for item in schedule:
        controller.moveit.move_group.set_planner_id(item['planner_id'])
        controller.moveit.move_group.set_planning_time(3.)
        print('EXPERIMENT_METHOD',item['global_trial'],item['method'],item['scene_id'],flush=True)
        controller.run()


if __name__=='__main__':main()
