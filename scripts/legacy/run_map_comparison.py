#!/usr/bin/env python3
"""Shared author NBV + checked executor; only extra collision hull inclusion varies."""
import json,os
from pathlib import Path
import rospy
import active_grasp
ROOT=Path(__file__).resolve().parents[3]
active_grasp.__path__.append(str(ROOT/'active_grasp_project/src/active_grasp'))
from active_grasp.expanded_map import ExpandedMapController,ExpandedMapNBV
from active_grasp.srv import Seed
from robot_helpers.ros import tf

def main():
    output=Path(os.environ['BASELINE_OUTPUT'])
    plan=json.loads((output/'experiment_plan.json').read_text())
    protocol=json.loads((output/'protocol.json').read_text())
    rospy.init_node('grasp_controller');tf.init()
    controller=ExpandedMapController(ExpandedMapNBV())
    rospy.ServiceProxy('seed',Seed)(protocol['scene_seed']);rospy.sleep(2.)
    for item in plan['trials']:
        controller.map_mode=item['method'];controller.executor_log={}
        controller.moveit.move_group.set_planner_id('RRTConnect')
        controller.moveit.move_group.set_planning_time(3.)
        print('MAP_METHOD',item['global_trial'],item['method'],item['scene_id'],flush=True)
        controller.run()

if __name__=='__main__':main()
