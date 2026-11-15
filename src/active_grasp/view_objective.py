"""Pure scoring helpers for the controlled task × motion ablation.

No ROS or simulator dependency. A failed path is a hard exclusion, never a
finite penalty that a sufficiently large information gain could outweigh.
"""
import numpy as np


def joint_path_length(positions):
    """Sum of Euclidean increments in the seven arm joints, in radians.

    Use the entire planned/executed curve, not just endpoint displacement.
    Panda joints have bounded ranges, so do not wrap differences at pi.
    """
    q = np.asarray(positions, dtype=float)
    return float(np.linalg.norm(np.diff(q, axis=0), axis=1).sum()) if len(q) > 1 else 0.0


def rank_views(gains, costs, feasible, motion_weight=0.0):
    """Normalize over the same feasible set, return scores and selected index.

    Equal gains are resolved by stable candidate order when motion_weight=0.
    Scores are intentionally not probabilities. None means no feasible path.
    """
    gains, costs = np.asarray(gains, float), np.asarray(costs, float)
    feasible = np.asarray(feasible, bool)
    if gains.shape != costs.shape or gains.shape != feasible.shape:
        raise ValueError('Candidate arrays must have identical shapes')
    valid = feasible & np.isfinite(gains) & np.isfinite(costs) & (costs >= 0) & (gains >= 0)
    scores = np.full(gains.shape, -np.inf)
    if not valid.any():
        return scores, None
    scores[valid] = (gains[valid] / max(gains[valid].sum(), 1e-12)
                     - motion_weight * costs[valid] / max(costs[valid].sum(), 1e-12))
    return scores, int(np.argmax(scores))
