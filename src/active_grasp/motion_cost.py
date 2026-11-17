"""Pluggable camera-motion cost, evaluated on already checked trajectories.

No ROS, simulator truth or execution outcomes are inputs. Costs cannot make an
unchecked/infeasible path selectable. A duration is the planner's prediction
for its entire timed trajectory, not computation time or realized task time.
"""
from dataclasses import asdict, dataclass
from typing import Callable, Mapping, Optional
import numpy as np
from .view_objective import rank_views


@dataclass(frozen=True)
class MotionCostConfig:
    weight: float = 0.0
    metric: str = 'trajectory_time'
    rule: str = 'normalized_difference'
    reference_cost: float = 1.0
    exponent: float = 2.0

    def __post_init__(self):
        if not np.isfinite(self.weight) or self.weight < 0:
            raise ValueError('Motion weight must be finite and nonnegative')
        if self.metric not in ('trajectory_time', 'joint_path_length'):
            raise ValueError('Unknown motion metric')
        if self.rule not in ('normalized_difference', 'discounted_gain'):
            raise ValueError('Unknown ranking rule')
        if not np.isfinite(self.reference_cost) or self.reference_cost <= 0:
            raise ValueError('reference_cost must be positive, in seconds or radians')
        if not np.isfinite(self.exponent) or self.exponent <= 0:
            raise ValueError('Discount exponent must be positive')


def _number(value):
    try:
        number = float(value)
        return number if np.isfinite(number) and number >= 0 else np.inf
    except (TypeError, ValueError):
        return np.inf


def _json_numbers(values):
    return [float(v) if np.isfinite(v) else None for v in values]


def rank_motion_views(gains, paths, config=MotionCostConfig(),
                      cost_provider: Optional[Callable[[Mapping], float]] = None):
    """Return (scores, chosen index, JSON-safe evidence).

    A custom provider may replace the cost estimate, but cannot change the
    hard path gate. At weight zero, use the legacy joint-length validity and
    exact legacy score arithmetic; missing duration must not change baseline.
    Whole-path information integration and grasp-action cost are not included.
    """
    gains = np.asarray(gains, dtype=float)
    if gains.ndim != 1 or len(gains) != len(paths):
        raise ValueError('One information gain is required per path')
    if not np.isfinite(gains).all() or (gains < 0).any():
        raise ValueError('Information gains must be finite and nonnegative')
    checked = np.array([bool(p.get('checked', True)) and bool(p.get('feasible'))
                        and bool(p.get('points')) for p in paths], dtype=bool)
    legacy_cost = np.array([_number(p.get('joint_path_rad')) for p in paths])
    field = 'duration_s' if config.metric == 'trajectory_time' else 'joint_path_rad'
    # Providers are never invoked on failed or unqueried paths.
    costs = np.array([_number(cost_provider(p) if cost_provider else p.get(field))
                      if ok else np.inf for p, ok in zip(paths, checked)])
    valid = checked & np.isfinite(legacy_cost if config.weight == 0 else costs)
    gain_term = np.zeros(len(paths)); cost_term = np.zeros(len(paths))
    gain_term[valid] = gains[valid] / max(gains[valid].sum(), 1e-12)
    scores = np.full(len(paths), -np.inf)
    if config.weight == 0:
        scores, chosen = rank_views(gains, legacy_cost, checked, 0.)
    elif config.rule == 'normalized_difference':
        cost_term[valid] = costs[valid] / max(costs[valid].sum(), 1e-12)
        scores[valid] = gain_term[valid] - config.weight * cost_term[valid]
        chosen = int(np.argmax(scores)) if valid.any() else None
    else:
        cost_term[valid] = costs[valid] / config.reference_cost
        with np.errstate(over='ignore'):
            scores[valid] = gain_term[valid] / (1 + config.weight * cost_term[valid])**config.exponent
        chosen = int(np.argmax(scores)) if valid.any() else None
    reasons = ['eligible' if ok else ('unchecked_or_infeasible_path' if not checked[i]
               else 'missing_or_invalid_cost') for i, ok in enumerate(valid)]
    return scores, chosen, dict(config=asdict(config),
        cost_units='seconds' if config.metric == 'trajectory_time' else 'radians',
        cost_source='custom_provider' if cost_provider else 'checked_planner_trajectory',
        cost_is_prediction=True, legacy_zero_weight=config.weight == 0,
        information_before_cost=gains.tolist(), information_normalized=gain_term.tolist(),
        raw_costs=_json_numbers(costs), cost_terms=cost_term.tolist(),
        eligible=valid.tolist(), exclusion_reasons=reasons, scores=_json_numbers(scores),
        chosen=chosen)
