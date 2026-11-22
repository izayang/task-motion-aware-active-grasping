"""Part-task experiment using the established full-system recorder/runner."""
from pathlib import Path
import sys,json,os
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'runtime/efficiency'))
import run_trials as shared
from active_grasp.graspgen_policy import GraspGenPartPolicy
from active_grasp.part_controller import PartGraspController
from active_grasp.part_task import PartTask
from active_grasp.motion_cost import MotionCostConfig

shared.AuditedTaskPolicy=GraspGenPartPolicy

def configure(controller,item):
    controller.configure_motion_objective(MotionCostConfig(**item['motion_objective']))
    controller.configure_collision_profile('observed_geometry_only')
    controller.configure_grasp_execution('activegrasp')
    controller.author_candidate_limit=item.get('author_candidate_limit',1)
    controller.author_complete_approach=item.get('author_complete_approach',False)
    controller.author_planning_feedback=item.get('author_planning_feedback',False)
    controller.author_grasp_map=item.get('author_grasp_map','local_hulls')
    controller.bounded_execution=item.get('bounded_execution',False)
    controller.motion_feasibility=item.get('motion_feasibility',False)
    controller.arm_configurations=item.get('arm_configurations',False)
    controller.candidate_screening=item.get('candidate_screening',False)
    controller.screen_table_crossing=item.get('screen_table_crossing',False)
    controller.one_validation_revisit=item.get('one_validation_revisit',False)
    controller.revisit_endpoint_window=item.get('revisit_endpoint_window',False)
    controller.balanced_search=item.get('balanced_search',False)
    controller.motion_check_budget_s=float(item.get('motion_check_budget_s',1.5))
    if not 0 < controller.motion_check_budget_s < float('inf'):
        raise ValueError('Motion check budget must be positive and finite')
    execution_collision=item.get('execution_collision', 'legacy')
    if execution_collision not in ('legacy', 'observed'):
        raise ValueError(f'Unknown grasp collision mode: {execution_collision}')
    controller.observed_execution_collision=execution_collision == 'observed'
    controller.execution_support_top_padding_m = float(item.get('execution_support_top_padding_m', .003))
    controller.execution_support_replacement = item.get('execution_support_replacement', 'legacy_p95')
    controller.execution_obstacle_margin_m = float(item.get('execution_obstacle_margin_m', 0.))
    if (controller.execution_support_replacement not in ('legacy_p95', 'covered_median')
            or not 0 <= controller.execution_support_top_padding_m <= .003
            or not 0 <= controller.execution_obstacle_margin_m <= .005):
        raise ValueError('Invalid execution support replacement or collision margin')
    controller.record_execution_trajectories=item.get('record_execution_trajectories', False)
    controller.planning_scene_recording_dir = None
    if item.get('record_planning_scenes', False):
        trial = item['global_trial']
        controller.planning_scene_recording_dir = Path(os.environ['BASELINE_OUTPUT']) / 'planning_scenes' / f'{trial:03d}'
    controller.policy.known_table_prior=item.get('known_table_prior')
    controller.policy.observed_sweep_weight=item.get('observed_sweep_weight',0.)
    controller.policy.table_refinement=item.get('table_refinement',False)
    controller.policy.contact_refinement=item.get('contact_refinement',False)
    controller.policy.support_surface_preference=item.get('support_surface_preference',False)
    controller.policy.direction_diversity=item.get('direction_diversity',False)
    if controller.policy.observed_sweep_weight>0:
        from active_grasp.observed_sweep_cost import ObservedHandSweepCost
        if not hasattr(controller.policy,'observed_sweep_model'):
            controller.policy.observed_sweep_model=ObservedHandSweepCost()
            controller.policy.observed_sweep_model.warmup()
    if controller.screen_table_crossing and not (controller.observed_execution_collision and controller.policy.known_table_prior
            and controller.policy.observed_sweep_weight>0):
        raise ValueError('The table crossing screen requires observed execution, a calibrated table and hand geometry')
    controller.observed_motion_selection=item.get('observed_motion_selection',False)
    if controller.observed_execution_collision and not (
            controller.observed_motion_selection and controller.motion_feasibility):
        raise ValueError('Observed execution requires the bounded motion candidate selector')
    if controller.observed_motion_selection:
        from active_grasp.observed_motion_selection import ObservedMotionCost
        if not hasattr(controller,'observed_motion_model'):
            controller.observed_motion_model=ObservedMotionCost()
            controller.observed_motion_model.warmup()
        if controller.motion_feasibility and not hasattr(controller,'action_feasibility_model'):
            from active_grasp.action_feasibility import ActionFeasibility
            controller.action_feasibility_model=ActionFeasibility(controller.observed_motion_model)
            controller.action_feasibility_model.warmup()
        if controller.arm_configurations and not hasattr(controller,'arm_configuration_model'):
            from active_grasp.arm_configurations import ArmConfigurations
            controller.arm_configuration_model=ArmConfigurations(controller.observed_motion_model.robot)
    controller.policy.configure_part_task(PartTask(item['part_task_name'],tuple(item['allowed_parts']),item['task']),
        scoring=item.get('information','region' if item['method']=='part_nbv' else 'geometry')!='geometry')
    controller.policy.configure_backend(item.get('backend','vgn'),
        item.get('information','region' if item['method']=='part_nbv' else 'geometry'),
        item.get('backend_seed',17000))
    controller.policy.weighted=controller.policy.information_mode!='geometry'
    controller.policy.finger_contact_guard=item.get('finger_contact_guard',False)
    controller.policy.support_cost_weight=item.get('support_cost_weight',0.)
    controller.policy.support_best_stable=item.get('support_best_stable',False)
    controller.policy.fast_contacts=item.get('fast_contacts',False)
    controller.contact_path_samples=item.get('contact_path_samples',False)
    if controller.policy.fast_contacts:
        from active_grasp.fast_contact import warmup_fast_contact
        warmup_fast_contact()

if __name__=='__main__':
    shared.main(controller_factory=PartGraspController,configure_trial=configure)
    # The shared runner's historical task_success checks ONLY approach angle.
    # Do not expose it as part compliance. A separate offline physical-contact
    # audit computes the real part-task success after the simulator stops.
    path=Path(os.environ['BASELINE_OUTPUT'])/'trial_records.json'
    records=json.loads(path.read_text())
    for row in records:
        row['legacy_direction_success']=row.pop('task_success')
        row['task_success']=None
        row['part_success_status']='pending_offline_bilateral_contact_audit'
    path.write_text(json.dumps(records,indent=2)+'\n')
