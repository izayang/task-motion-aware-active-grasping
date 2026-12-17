#!/usr/bin/env python3
"""Original closed-loop observation; paired execution-only intervention."""
import json,os
from pathlib import Path
import rospy
import active_grasp
ROOT=Path(__file__).resolve().parents[3]
active_grasp.__path__.append(str(ROOT/'active_grasp_project/src/active_grasp'))
from active_grasp.checked_executor import CheckedGraspController
from active_grasp.policy import make
from active_grasp.srv import Seed
from robot_helpers.ros import tf

def main():
    output=Path(os.environ['BASELINE_OUTPUT'])
    schedule=json.loads((output/'experiment_plan.json').read_text())['trials']
    protocol=json.loads((output/'protocol.json').read_text())
    rospy.init_node('grasp_controller');tf.init()
    controller=CheckedGraspController(make('nbv'))
    rospy.ServiceProxy('seed',Seed)(protocol['scene_seed']);rospy.sleep(2.)
    for item in schedule:
        controller.execution_mode=item['method']
        controller.executor_log={}
        controller.moveit.move_group.set_planner_id(item['planner_id'])
        controller.moveit.move_group.set_planning_time(3.)
        print('EXECUTOR_METHOD',item['global_trial'],item['method'],item['scene_id'],flush=True)
        controller.run()

if __name__=='__main__':main()
