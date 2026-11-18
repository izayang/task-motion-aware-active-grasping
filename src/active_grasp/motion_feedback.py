"""Motion-cost extension of the established 12-frame task-feedback branch.

All view paths are planned, with recovery-endpoint waiting retained. Do not
combine this experiment with lazy view queries or early recovery interrupts.
"""
from .efficient_feedback import EfficientFeedbackController
from .motion_cost import MotionCostConfig, rank_motion_views
from .collision_profile import configure_collision_profile


class MotionCostFeedbackController(EfficientFeedbackController):
    def __init__(self, policy, objective=None, collision_profile="observed_geometry_only",
                 grasp_execution_profile="activegrasp"):
        super().__init__(policy)
        self.configure_collision_profile(collision_profile)
        self.configure_grasp_execution(grasp_execution_profile)
        self.configure_motion_objective(objective or MotionCostConfig())

    def configure_collision_profile(self, name):
        """Restore strict_depth_evidence explicitly for historical settings."""
        return configure_collision_profile(self, name)

    def configure_motion_objective(self, config, cost_provider=None):
        if not isinstance(config, MotionCostConfig):
            raise TypeError('Expected MotionCostConfig')
        self.motion_objective = config
        self.motion_cost_provider = cost_provider
        self.motion_weight = config.weight

    def plan_ranked_views(self, views, q, gains):
        if self.lazy_views or self.event_recovery:
            raise ValueError('Motion-cost experiment retains exhaustive planning and endpoint recovery')
        return super().plan_ranked_views(views, q, gains)

    def rank_planned_views(self, gains, paths):
        return rank_motion_views(gains, paths, self.motion_objective, self.motion_cost_provider)
