"""Use the established physics recorder, task filters and checked executor."""
import sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[3]
sys.path.insert(0,str(ROOT/'runtime/efficiency'))
import run_trials as shared
from active_grasp.path_feedback import PathInformationFeedbackController
from active_grasp.motion_cost import MotionCostConfig


def configure(controller, item):
    assert item['recovery'] and not item['lazy_views'] and not item['event_recovery']
    assert item['stability_window']==12 and item['score_method']=='contact'
    controller.configure_motion_objective(MotionCostConfig(**item['motion_objective']))
    controller.information_mode=item['information_mode']
    controller.path_samples=item['path_samples']


if __name__=='__main__':
    shared.main(controller_factory=PathInformationFeedbackController,configure_trial=configure)
