"""Use the established full-system runner with the explicit all-direction task."""
from pathlib import Path
import sys
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'runtime/efficiency'))
import run_trials as shared
from active_grasp.motion_feedback import MotionCostFeedbackController
from active_grasp.motion_cost import MotionCostConfig

def configure(controller,item):
    assert item['task']=='unconstrained'
    controller.configure_motion_objective(MotionCostConfig(**item['motion_objective']))
    controller.configure_collision_profile(item['collision_profile'])
    # Old registered plans predate this switch and retain their checked stage.
    controller.configure_grasp_execution(item.get('grasp_execution_profile','checked'))

if __name__=='__main__':
    shared.main(controller_factory=MotionCostFeedbackController,configure_trial=configure)
