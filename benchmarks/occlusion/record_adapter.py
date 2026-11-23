"""Use the fixture's fixed labels only in the simulator-side renderer."""
import json
from pathlib import Path
import runpy
import sys
import numpy as np

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[1]
sys.path.insert(0,str(ROOT/'scripts/part_grasp'))
import visible_sensor

original_init=visible_sensor.VisiblePartRenderer.__init__
def frozen_init(self,asset,uid):
    original_init(self,asset,uid)
    object_id=json.loads((Path(asset)/'asset.json').read_text())['object_id']
    with np.load(HERE/'annotations'/f'{object_id}.npz') as labels:
        self.labels=labels['face_part_ids'].copy()
visible_sensor.VisiblePartRenderer.__init__=frozen_init

if __name__=='__main__':
    runpy.run_path(str(ROOT/'scripts/part_grasp/record_adapter.py'),run_name='__main__')
