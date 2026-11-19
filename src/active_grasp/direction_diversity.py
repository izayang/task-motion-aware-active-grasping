"""Preserve alternative approach directions within the existing candidate budget."""
import numpy as np


def approach_group(pose):
    angle = float(np.degrees(np.arccos(np.clip(-pose[2, 2], -1., 1.))))
    return 0 if angle <= 30 else 1 if angle < 60 else 2 if angle <= 120 else 3


def diverse_order(poses, priorities, reserve=1):
    """Reserve directions without enlarging a shortlist or changing scores."""
    order = sorted(range(len(poses)), key=lambda i: -priorities[i])
    groups = {g: [] for g in range(4)}
    for i in order:
        groups[approach_group(poses[i])].append(i)
    prefix = []
    for rank in range(reserve):
        layer = [ids[rank] for ids in groups.values() if len(ids) > rank]
        prefix.extend(sorted(layer, key=lambda i: -priorities[i]))
    used = set(prefix)
    return prefix + [i for i in order if i not in used]
