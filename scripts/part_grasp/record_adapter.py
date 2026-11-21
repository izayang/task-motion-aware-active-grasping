"""Add visible-only part camera to the existing shared physics recorder."""
from pathlib import Path
import runpy
from active_grasp import simulation
from active_grasp.simulation import Simulation
from visible_sensor import VisiblePartRenderer,install_camera_plugin
from scene_initialization import CachedVisualYamlScene, settle_scene

ROOT=Path(__file__).resolve().parents[2]
original_get_scene = simulation.get_scene


def get_scene(scene_id):
    if scene_id.endswith('.yaml'):
        return CachedVisualYamlScene(scene_id)
    return original_get_scene(scene_id)


simulation.get_scene = get_scene
Simulation.check_for_grasps=lambda self,bbox:True
# A task names the target object explicitly in this experiment. The same
# supplied target and AABB are used by every comparison method.
Simulation.select_target=lambda self:self.scene.object_uids[0]
original_reset=Simulation.reset
def reset(self):
    # A previous trajectory can leave a stale Bullet position target behind.
    # Hold the reset configuration during the author's initial physics steps.
    self.arm.set_desired_joint_positions([0., -1.39, 0., -2.36, 0., 1.57, .79])
    bbox=original_reset(self)
    # All comparison arms start from a stationary scene. Recompute the shared
    # target ROI after passive settling, before recording or perception starts.
    self.arm.set_desired_joint_positions(self.scene.scene['q'])
    settle_scene(self)
    bbox=self.get_target_bbox(self.scene.object_uids[0])
    self.camera.visible_part_renderer=VisiblePartRenderer(
        self.scene.scene['objects'][0]['object_id'],self.scene.object_uids[0])
    return bbox
Simulation.reset=reset

# Install the annotated-camera adapter at the author's existing plugin seam;
# leave the author file and the shared cancellation/physics recorder untouched.
original_run_path=runpy.run_path
def run_path(path,*args,**kwargs):
    result=original_run_path(path,*args,**kwargs)
    if Path(path).resolve()==ROOT/'scripts/bt_sim_node.py':
        install_camera_plugin(result['CameraPlugin'])
    return result
runpy.run_path=run_path
runpy.run_path(str(ROOT/'runtime/efficiency/record_sim.py'),run_name='__main__')
