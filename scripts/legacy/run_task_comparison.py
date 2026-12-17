#!/usr/bin/env python3
"""Paired complete-system geometry/task-scoring pilot with shared task rules."""
import json
import os
from pathlib import Path
import rospy
import active_grasp

ROOT=Path(__file__).resolve().parents[3]
active_grasp.__path__.append(str(ROOT/'active_grasp_project/src/active_grasp'))
from active_grasp.task_nbv import TaskNextBestView
from active_grasp.controller import GraspController
from active_grasp.srv import Seed
from robot_helpers.ros import tf


def main():
    output=Path(os.environ['BASELINE_OUTPUT'])
    schedule=json.loads((output/'experiment_plan.json').read_text())['trials']
    protocol=json.loads((output/'protocol.json').read_text())
    rospy.init_node('grasp_controller');tf.init()
    policy=TaskNextBestView()
    controller=GraspController(policy)
    rospy.ServiceProxy('seed',Seed)(protocol['scene_seed']);rospy.sleep(2.)
    for item in schedule:
        policy.task=item['task'];policy.weighted=item['method']=='task_weighted'
        print('TASK_METHOD',item['global_trial'],item['task'],item['method'],item['scene_id'],flush=True)
        controller.run()
        (output/f"decisions_trial_{item['global_trial']:02d}.json").write_text(json.dumps(policy.decision_trace,indent=2)+'\n')


if __name__=='__main__':main()
