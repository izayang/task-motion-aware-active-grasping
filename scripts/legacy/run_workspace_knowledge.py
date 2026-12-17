"""Keep the shared physics recorder, filters and executor for all three arms."""
import sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[3]
sys.path.insert(0,str(ROOT/'runtime/efficiency'))
import run_trials as shared
from active_grasp.knowledge_feedback import KnowledgeFeedbackController
from active_grasp.motion_cost import MotionCostConfig


def configure(controller,item):
    assert item['recovery'] and not item['lazy_views'] and not item['event_recovery']
    assert item['stability_window']==12 and item['information_mode']=='endpoint'
    controller.configure_motion_objective(MotionCostConfig(**item['motion_objective']))
    controller.configure_workspace(item['workspace_prior'],item['use_known_free_prior'])


if __name__=='__main__':shared.main(controller_factory=KnowledgeFeedbackController,configure_trial=configure)
