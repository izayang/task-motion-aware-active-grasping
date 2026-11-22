"""Simulator-only passive settling before sensing, fusion and task timing."""
import json
import os
from pathlib import Path
import time
import numpy as np
import pybullet as p


def settle_scene(simulation, timeout_sim_s=20., quiet_sim_s=1.):
    """Require all task objects to remain quiet; never freeze a moving object.

    This is scene setup, not a task success tolerance or online state input.
    Physics runs normally. Hidden poses/velocities are written only to audit.
    """
    uids = list(simulation.scene.object_uids)
    before = [p.getBasePositionAndOrientation(uid) for uid in uids]
    quiet, required = 0, int(round(quiet_sim_s*simulation.rate))
    start = time.monotonic()
    maximum_linear, maximum_angular = 0., 0.
    for steps in range(int(timeout_sim_s*simulation.rate)):
        p.stepSimulation()
        velocities = [p.getBaseVelocity(uid) for uid in uids]
        maximum_linear = max((float(np.linalg.norm(v)) for v,w in velocities), default=0.)
        maximum_angular = max((float(np.linalg.norm(w)) for v,w in velocities), default=0.)
        quiet = quiet+1 if maximum_linear < .001 and maximum_angular < .01 else 0
        if quiet >= required:
            break
    result = dict(status='stationary' if quiet>=required else 'initialization_failed',
        simulated_s=(steps+1)/simulation.rate, wall_s=time.monotonic()-start,
        required_quiet_sim_s=quiet_sim_s, linear_threshold_m_s=.001,
        angular_threshold_rad_s=.01, final_max_linear_m_s=maximum_linear,
        final_max_angular_rad_s=maximum_angular, initial_poses=before,
        settled_poses=[p.getBasePositionAndOrientation(uid) for uid in uids],
        geometry_exposed_to_online_policy=False,
        scene_config=str(simulation.scene.config_path))
    output = Path(os.environ['BASELINE_OUTPUT'])/'scene_initialization.jsonl'
    with output.open('a') as handle:
        handle.write(json.dumps(result)+'\n')
    if result['status'] != 'stationary':
        raise RuntimeError('Scene initialization failed: task objects did not settle; no grasp trial started')
    return result
