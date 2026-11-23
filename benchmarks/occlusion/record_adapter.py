"""Use the fixture's fixed labels only in the simulator-side renderer."""
import json
from pathlib import Path
import runpy
import sys
import numpy as np
import pybullet as p

HERE=Path(__file__).resolve().parent
ROOT=HERE.parents[1]
sys.path.insert(0,str(ROOT/'scripts/part_grasp'))
import visible_sensor
from active_grasp import simulation


class CachedVisualYamlScene(simulation.YamlScene):
    """Reuse fixed-scale graphics; recreate physics bodies on every reset."""
    def add_support(self,pos):
        self.support_uid=p.loadURDF(str(self.support_urdf),pos,globalScaling=.3,
            flags=p.URDF_ENABLE_CACHED_GRAPHICS_SHAPES)

    def add_object(self,urdf,ori,pos,scale=1.):
        # This Bullet cache is keyed by filename, so never mix object scales.
        if scale!=1. or urdf.resolve()==self.support_urdf.resolve():
            return super().add_object(urdf,ori,pos,scale)
        uid=p.loadURDF(str(urdf),pos,ori.as_quat(),globalScaling=scale,
            flags=p.URDF_ENABLE_CACHED_GRAPHICS_SHAPES)
        self.object_uids.append(uid)
        return uid


original_get_scene=simulation.get_scene
def get_scene(scene_id):
    return CachedVisualYamlScene(scene_id) if scene_id.endswith('.yaml') else original_get_scene(scene_id)
simulation.get_scene=get_scene

original_init=visible_sensor.VisiblePartRenderer.__init__
def frozen_init(self,asset,uid):
    original_init(self,asset,uid)
    object_id=json.loads((Path(asset)/'asset.json').read_text())['object_id']
    with np.load(HERE/'annotations'/f'{object_id}.npz') as labels:
        self.labels=labels['face_part_ids'].copy()
visible_sensor.VisiblePartRenderer.__init__=frozen_init

if __name__=='__main__':
    runpy.run_path(str(ROOT/'scripts/part_grasp/record_adapter.py'),run_name='__main__')
