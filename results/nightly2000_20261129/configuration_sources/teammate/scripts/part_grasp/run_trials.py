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
    controller.policy.voi_early_stop = item.get('voi_early_stop', False)
    controller.approach_occluder_soft_rank = item.get('approach_occluder_soft_rank', False)
    if controller.policy.voi_early_stop:
        from active_grasp.observed_obstacles import obstacle_map
        controller.policy.voi_obstacles = obstacle_map(controller)
    controller.approach_backup = item.get('approach_backup', False)
    controller.observation_protocol = item.get('observation_protocol')
    controller.policy.voi_mode = controller.observation_protocol == 'voi_g4'
    if controller.observation_protocol == 'random_nbv':
        controller.random_view_key = (item['case_id'], item['backend_seed'])
    if controller.observation_protocol == 'gcn':
        from active_grasp.gcn_ranker import GCNRanker
        if not hasattr(controller, 'gcn_ranker'):
            controller.gcn_ranker = GCNRanker()
        controller.gcn_ranker.seed = item['run_seed']
    controller.arc_sign = item.get('arc_sign', 1)
    controller.configure_motion_objective(MotionCostConfig(**item['motion_objective']))
    controller.configure_collision_profile('observed_geometry_only')
    controller.configure_grasp_execution('activegrasp')
    controller.author_candidate_limit=item.get('author_candidate_limit',1)
    controller.author_complete_approach=item.get('author_complete_approach',False)
    controller.author_planning_feedback=item.get('author_planning_feedback',False)
    controller.author_grasp_map=item.get('author_grasp_map','local_hulls')
    controller.bounded_execution=item.get('bounded_execution',False)
    controller.motion_feasibility=item.get('motion_feasibility',False)
    controller.pregrasp_hand_check=item.get('pregrasp_hand_check',False)
    controller.pregrasp_route_repair=item.get('pregrasp_route_repair',False)
    controller.check_final_approach=item.get('check_final_approach',False)
    controller.reasoned_recovery=item.get('reasoned_recovery',False)
    controller.arm_configurations=item.get('arm_configurations',False)
    controller.candidate_screening=item.get('candidate_screening',False)
    controller.balanced_search=item.get('balanced_search',False)
    controller.contact_recovery_enabled=item.get('contact_recovery',True)
    controller.camera_safety_enabled=item.get('camera_safety',True)
    controller.bounded_candidate_recovery_enabled=item.get('bounded_candidate_recovery',True)
    controller.policy.contact_readiness_enabled=item.get('contact_readiness',False) or controller.policy.voi_early_stop
    controller.motion_check_budget_s=1.5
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
    controller.observed_motion_selection=item.get('observed_motion_selection',False)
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
    controller.contact_time_discount=item.get('contact_time_discount',False)
    controller.policy.view_action_feedback=item.get('view_action_feedback',False)
    controller.policy.reuse_view_evidence=item.get('reuse_view_evidence',False)
    controller.view_action_lookahead=item.get('view_action_lookahead',False)
    controller.coupled_observation_action=item.get('coupled_observation_action',False)
    if controller.coupled_observation_action and (not controller.motion_feasibility or
            controller.view_action_lookahead or controller.contact_path_samples or controller.contact_time_discount):
        raise ValueError('Coupled observation uses shared action checking without other lookahead/path-time ablations')
    if controller.view_action_lookahead:
        if (not controller.policy.view_action_feedback or not controller.motion_feasibility
                or controller.contact_path_samples or controller.contact_time_discount):
            raise ValueError('Action lookahead requires shared action feedback and feasibility, without path/time ablations')
    if controller.contact_time_discount:
        objective=controller.motion_objective
        if (not controller.contact_path_samples or objective.metric!='trajectory_time'
                or objective.rule!='discounted_gain' or objective.weight<=0):
            raise ValueError('Contact time discount requires sampled paths and positive time discount')
        # This is an equivalent information discount, not a shorter execution
        # trajectory or a prediction of the actual stopping time.
        controller.configure_motion_objective(objective,cost_provider=lambda path:
            path.get('information_equivalent_cost_s',path.get('duration_s')))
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
    temp = path.with_suffix('.tmp')
    temp.write_text(json.dumps(records,indent=2)+'\n')
    temp.replace(path)
