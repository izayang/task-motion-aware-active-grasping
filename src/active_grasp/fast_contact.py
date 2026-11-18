"""Compiled equivalents of the existing visible-contact checks.

No thresholds, candidate ordering, labels, or stability rules are relaxed.
Kernels are warmed outside trial timing. Python reference remains selectable.
"""
import numpy as np
from numba import njit


@njit(cache=True)
def _pad_extrema(points, poses):
    ids = np.full((len(poses), 2), -1, np.int64)
    values = np.zeros((len(poses), 2))
    counts = np.zeros(len(poses), np.int64)
    for k in range(len(poses)):
        low, high = np.inf, -np.inf
        for i in range(len(points)):
            dx = points[i, 0] - poses[k, 0, 3]
            dy = points[i, 1] - poses[k, 1, 3]
            dz = points[i, 2] - poses[k, 2, 3]
            x = dx * poses[k, 0, 0] + dy * poses[k, 1, 0] + dz * poses[k, 2, 0]
            y = dx * poses[k, 0, 1] + dy * poses[k, 1, 1] + dz * poses[k, 2, 1]
            z = dx * poses[k, 0, 2] + dy * poses[k, 1, 2] + dz * poses[k, 2, 2]
            if abs(y) < .010 and .080 < z < .112 and abs(x) < .040:
                counts[k] += 1
                if x < low:
                    low = x
                    ids[k, 0] = i
                if x > high:
                    high = x
                    ids[k, 1] = i
        if counts[k] > 1:
            values[k, 0], values[k, 1] = low, high
    return ids, values, counts


def fast_contact_evidence(points, labels, poses, allowed):
    points = np.asarray(points, dtype=np.float64)
    poses = np.asarray(poses, dtype=np.float64).reshape(-1, 4, 4)
    ids, extrema, counts = _pad_extrema(points, poses)
    permitted = np.isin(labels, allowed)
    result = []
    for pair, (lo, hi), count in zip(ids, extrema, counts):
        e = dict(compatible=False, width=0., points=np.zeros((2, 3)), labels=[0, 0])
        if count > 1:
            width = float(hi - lo)
            e.update(width=width, points=points[pair], labels=np.asarray(labels)[pair].tolist(),
                     compatible=bool(lo < 0 < hi and .003 < width < .08 and permitted[pair].all()))
        result.append(e)
    return result


@njit(cache=True)
def _finger_veto(points, permitted, poses, origin, resolution, offsets):
    rejected = np.zeros(len(poses), np.bool_)
    for k in range(len(poses)):
        for sign in (-1, 1):
            best = -np.inf
            best_forbidden = -np.inf
            for i in range(len(points)):
                dx = points[i, 0] - poses[k, 0, 3]
                dy = points[i, 1] - poses[k, 1, 3]
                dz = points[i, 2] - poses[k, 2, 3]
                x = dx * poses[k, 0, 0] + dy * poses[k, 1, 0] + dz * poses[k, 2, 0]
                y = dx * poses[k, 0, 1] + dy * poses[k, 1, 1] + dz * poses[k, 2, 1]
                z = dx * poses[k, 0, 2] + dy * poses[k, 1, 2] + dz * poses[k, 2, 2]
                iy = int(np.rint((sign * y - origin[0]) / resolution))
                iz = int(np.rint((z - origin[1]) / resolution))
                if 0 <= iy < offsets.shape[0] and 0 <= iz < offsets.shape[1]:
                    q = sign * x - offsets[iy, iz]
                    if .0015 < q < .040:
                        best = max(best, q)
                        if not permitted[i]:
                            best_forbidden = max(best_forbidden, q)
            if best > -np.inf and best_forbidden >= best - .001:
                rejected[k] = True
    return rejected


def fast_finger_veto(model, points, labels, poses, evidence, allowed):
    indices = [i for i, e in enumerate(evidence) if e['compatible']]
    subset = np.asarray([poses[i] for i in indices], dtype=np.float64).reshape(-1, 4, 4)
    checks = _finger_veto(np.asarray(points, dtype=np.float64), np.isin(labels, allowed),
                         subset, model.origin, model.resolution, model.offsets)
    for i, forbidden in zip(indices, checks):
        evidence[i]['finger_mesh_forbidden'] = bool(forbidden)
        if forbidden:
            evidence[i]['compatible'] = False
    return int(checks.sum())


def warmup_fast_contact():
    points = np.array([[-.01, 0., .1], [.01, 0., .1]])
    poses = np.eye(4)[None]
    _pad_extrema(points, poses)
    _finger_veto(points, np.ones(2, bool), poses, np.zeros(2), .001, np.zeros((1, 1)))
