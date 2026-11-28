"""Pass visible geometry and shared candidate viewpoints to the isolated GCN runtime."""
import atexit
import json
import os
from pathlib import Path
import subprocess

import numpy as np


class GCNRanker:
    def __init__(self):
        root = Path(os.environ['BASELINE_ROOT'])
        self.worker = subprocess.Popen(
            [str(root / '.local/baseline/gcngrasp-venv/bin/python'), '-u',
             str(root / 'scripts/part_grasp/gcn_view_worker.py')],
            stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)
        atexit.register(self.close)
        if self.worker.stdout.readline().strip() != 'ready':
            raise RuntimeError('GCN worker failed to initialize')

    def close(self):
        if self.worker.poll() is None:
            self.worker.stdin.close()
            self.worker.wait(timeout=15)

    def score(self, policy, views):
        cloud = policy.world_tsdf.get_scene_cloud().voxel_down_sample(.007)
        payload = dict(target=policy.part_map.points.tolist(),
                       scene=(np.asarray(cloud.points) + policy.world_origin).tolist(),
                       cameras=[v.translation.tolist() for v in views],
                       seed=self.seed + len(policy.views))
        self.worker.stdin.write(json.dumps(payload) + '\n')
        self.worker.stdin.flush()
        result = json.loads(self.worker.stdout.readline())
        if 'losses' not in result:
            return None, result
        losses = np.asarray(result['losses'])
        return 1. + losses.max() - losses, result
