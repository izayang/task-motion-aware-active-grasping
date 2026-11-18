"""Add visible-only part camera to the existing shared physics recorder."""
from pathlib import Path
import runpy
from active_grasp.simulation import Simulation
from visible_sensor import VisiblePartRenderer,install_camera_plugin

ROOT=Path(__file__).resolve().parents[2]
Simulation.check_for_grasps=lambda self,bbox:True
# A task names the target object explicitly in this experiment. The same
# supplied target and AABB are used by every comparison method.
Simulation.select_target=lambda self:self.scene.object_uids[0]
original_reset=Simulation.reset
def reset(self):
    bbox=original_reset(self)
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
