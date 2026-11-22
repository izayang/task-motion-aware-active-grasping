"""Execute corrected one-shot versus feedback control and shared-backend geometry/task scoring."""
import json
import os
from pathlib import Path
import pickle
import sys
import time

import numpy as np
import rospy
from moveit_msgs.msg import PlanningSceneComponents
from std_msgs.msg import String
from std_srvs.srv import Trigger
import active_grasp

ROOT = Path(__file__).resolve().parents[2]
active_grasp.__path__.append(str(ROOT/'src/active_grasp'))
from active_grasp.controller import GraspController
from active_grasp.nbv import NextBestView
from active_grasp.policy import MultiViewPolicy
from active_grasp.efficient_feedback import EfficientFeedbackController
from active_grasp.checked_executor import CheckedGraspController
from active_grasp.srv import Seed
from robot_helpers.ros import tf
from vgn.detection import VGN
sys.path.insert(0,str(ROOT/'runtime/feedback'))
from audit_policy import AuditedTaskPolicy


def compatible(value, task):
    if task == 'unconstrained':
        return True
    return value is not None and (value <= 30 if task == 'top' else 60 <= value <= 120)


def angle(grasp):
    return None if grasp is None else float(np.rad2deg(np.arccos(np.clip(
        -grasp.pose.rotation.as_matrix()[2,2],-1,1))))


def main(controller_factory=EfficientFeedbackController, configure_trial=None):
    out = Path(os.environ['BASELINE_OUTPUT'])
    plan = json.loads((out/'experiment_plan.json').read_text())
    rospy.init_node('grasp_controller')
    tf.init()
    original = GraspController(NextBestView())
    planned = controller_factory(AuditedTaskPolicy())
    # Explicit contract of the author's noiseless Bullet camera: no surface
    # hit before far clip produces depth=1m. Never infer this for real RGB-D.
    assert not rospy.get_param('/bt_sim/cam_noise',False)
    planned.policy.depth_far_clip_free=1.0
    phase_pub = rospy.Publisher('/executor_audit/phase',String,queue_size=50)
    audit = rospy.ServiceProxy('/baseline/audit',Trigger)
    rospy.ServiceProxy('seed',Seed)(plan['seed'])
    rospy.sleep(2.)
    rows = []
    for item in plan['trials']:
        is_original = item['method'] == 'original'
        controller = original if is_original else planned
        if not is_original:
            planned.policy.task = item['task']
            planned.policy.score_method = item['score_method']
            planned.policy.weighted = item['score_method'] == 'contact'
            planned.policy.view_library = item['view_library']
            planned.motion_weight = 0.
            planned.recovery = item['recovery']
            planned.lazy_views = item.get('lazy_views',False)
            planned.event_recovery = item.get('event_recovery',False)
            planned.policy.T = item.get('stability_window',12)
            if configure_trial is not None:
                configure_trial(planned,item)
        controller.moveit.move_group.set_planner_id('RRTstarkConfigDefault' if is_original else 'RRTConnect')
        controller.moveit.move_group.set_planning_time(3.)
        events, frames = [], []
        original_executor = {}
        if is_original and item.get('record_execution_trajectories'):
            original_executor = dict(ee_link=controller.moveit.move_group.get_end_effector_link(),
                                     execution_events=[])
        counts = {'vgn':0}
        durations = {}
        starts = {}
        profiled = {'predict','integrate','gains','generate_views','refresh_observed_scene',
                    'plan_ranked_views','validate_candidates','execute_observation_path'}
        def phase(name):
            events.append(dict(phase=name,epoch_s=time.time()))
            phase_pub.publish(String(data=json.dumps(dict(trial=len(rows),phase=name))))
        planned.phase_callback = phase
        def profile(frame,event,arg):
            code=frame.f_code
            if code.co_name in profiled and ('active_grasp' in code.co_filename or 'vgn' in code.co_filename):
                if event=='call':starts[id(frame)]=time.monotonic()
                elif event=='return' and id(frame) in starts:
                    key=str(Path(code.co_filename).name)+':'+code.co_name
                    durations[key]=durations.get(key,0.)+time.monotonic()-starts.pop(id(frame))
            if event=='return' and frame.f_code is VGN.predict.__code__:
                counts['vgn'] += 1
            if is_original and event=='return' and frame.f_code is MultiViewPolicy.integrate.__code__:
                p=frame.f_locals['self']
                frames.append(dict(frame=len(p.views),angle=angle(p.best_grasp),epoch_s=time.time()))
            if is_original and event=='call' and frame.f_code is GraspController.search_grasp.__code__:
                phase('observation_motion')
            if is_original and event=='call' and frame.f_code is GraspController.execute_grasp.__code__:
                phase('grasp_execution')
            if (original_executor and event == 'call' and frame.f_back is not None
                    and frame.f_back.f_code is GraspController.execute_grasp.__code__):
                stage = None
                if code.co_name == 'execute':
                    stage = 'pregrasp_start'
                elif code.co_name == 'gotoL':
                    if 'target_ee_xyz_m' in original_executor:
                        stage = 'retreat_start'
                    else:
                        stage = 'approach_start'
                        original_executor['target_ee_xyz_m'] = frame.f_locals['target'].translation.tolist()
                elif code.co_name == 'grasp':
                    stage = 'closure_start'
                if stage:
                    original_executor['execution_events'].append(dict(stage=stage, epoch_s=time.time()))
        print('START',json.dumps(item),flush=True)
        start=time.monotonic()
        sys.setprofile(profile)
        try:
            info=controller.run()
        except Exception as exc:
            failure=dict(trial=item,error=repr(exc),observation_trace=getattr(controller,'observation_trace',[]),
                validation_trace=getattr(controller,'validation_trace',[]),path_decisions=getattr(controller,'path_decisions',[]))
            (out/f'infrastructure_failure_{item["global_trial"]:02d}.json').write_text(
                json.dumps(failure,indent=2,default=lambda x:x.item() if isinstance(x,np.generic) else str(x)))
            raise
        finally:
            sys.setprofile(None)
        phase('finished')
        truth=json.loads(audit().message)
        assert truth['trial']==len(rows)
        physical=bool(truth['final_lift_m']>.02 and truth['both_fingers_final'] and truth['consecutive_hold_steps']>=30)
        measured=truth['first_bilateral_contact_angle_deg']
        row=dict(**item,official=info,physical_success=physical,profile_inclusive_s=durations,
            efficiency_events=[] if is_original else planned.efficiency_events,
            task_success=physical and compatible(measured,item['task']),
            top_compatible_success=physical and compatible(measured,'top'),
            side_compatible_success=physical and compatible(measured,'side'),
            actual_contact_angle_deg=measured,selected_angle_deg=angle(controller.policy.best_grasp),
            wall_including_reset_s=time.monotonic()-start,vgn_calls=counts['vgn'],audit=truth,
            phase_events=events,observation_trace=frames if is_original else planned.observation_trace,
            stop_reason='author_stopping' if is_original else planned.stop_reason,
            executor=original_executor if is_original else planned.executor_log,
            path_decisions=[] if is_original else planned.path_decisions,
            pool_trace=[] if is_original else planned.policy.pool_trace,
            validation_trace=[] if is_original else planned.validation_trace,
            feedback_trace=[] if is_original else planned.feedback_trace)
        if not is_original:
            assert row['vgn_calls']==len(row['observation_trace'])==len(row['pool_trace'])
        rows.append(row)
        temp=out/'trial_records.tmp'
        temp.write_text(json.dumps(rows,indent=2,default=lambda x:x.item() if isinstance(x,np.generic) else str(x))+'\n');temp.replace(out/'trial_records.json')
        progress=out/'completed_trials.tmp'
        progress.write_text(str(len(rows)));progress.replace(out/'completed_trials.txt')
        print('RESULT',json.dumps({k:row[k] for k in ['global_trial','method','scene_id','physical_success','task_success','vgn_calls','stop_reason']}),info['result'],flush=True)
        rospy.sleep(.3)


if __name__=='__main__':
    main()
