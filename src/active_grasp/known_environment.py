"""Explicit table calibration input, independent of simulator/object state."""
import numpy as np


def parse_known_table(spec, expected_frame='panda_link0'):
    if spec['frame_id'] != expected_frame:
        raise ValueError(f"Table frame {spec['frame_id']} does not match {expected_frame}")
    height = float(spec['height_m'])
    lower = np.asarray(spec['xy_min_m'], dtype=float)
    upper = np.asarray(spec['xy_max_m'], dtype=float)
    if (not np.isfinite(height) or lower.shape != (2,) or upper.shape != (2,)
            or not np.isfinite(lower).all() or not np.isfinite(upper).all()
            or np.any(lower >= upper)):
        raise ValueError('Known table requires finite height and ordered XY bounds')
    return dict(frame_id=expected_frame, height_m=height,
                xy_min_m=lower.tolist(), xy_max_m=upper.tolist(),
                source='supplied_known_table', scope='horizontal_table_only')
