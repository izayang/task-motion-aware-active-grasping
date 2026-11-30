import numpy as np
PANDA_VIEW_VELOCITIES = .15 * np.array([2.175]*4 + [2.61]*3)
def joint_motion_time_proxy(q_curr, q_target):
    dq = np.abs(np.asarray(q_target) - np.asarray(q_curr))
    return float(max(np.max(dq / PANDA_VIEW_VELOCITIES), .35 * np.linalg.norm(dq)))
