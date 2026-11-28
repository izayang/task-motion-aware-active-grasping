"""Rank observation endpoints before requesting arm trajectories."""
import numpy as np


def cheap_view_order(current, positions, gains, corridor=None):
    gains = np.asarray(gains, dtype=float)
    if corridor is not None and np.sum(corridor) > 0:
        gains = .5 * (gains / max(gains.sum(), 1e-12) + np.asarray(corridor) / np.sum(corridor))
    distances = np.linalg.norm(np.asarray(positions) - np.asarray(current), axis=1)
    scores = gains / max(gains.max(), 1e-12) - .25 * distances / max(distances.max(), 1e-12)
    order = np.argsort(-scores, kind='stable').tolist()
    return order, dict(method='lazy_g4', endpoint_gain=gains.tolist(),
                       distance_m=distances.tolist(), scores=scores.tolist(), weight=.25)
