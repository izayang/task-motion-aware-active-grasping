"""Read-only rendering of recorded experiment states in a separate Bullet world."""
from pathlib import Path
import numpy as np
import pybullet as p
import yaml
from robot_helpers.bullet import BtCamera
ROOT=Path(__file__).resolve().parents[2]

class Replay:
    def __init__(self,config):
        p.resetSimulation()
        cfg=yaml.safe_load(Path(config).read_text())
        self.arm=p.loadURDF(str(ROOT/'assets/franka/panda_arm_hand.urdf'),useFixedBase=True)
        p.loadURDF(str(ROOT/'assets/plane/model.urdf'),cfg['center'],globalScaling=.3)
        self.objects=[p.loadURDF(str(Path(o['object_id'])/'model.urdf'),globalScaling=o['scale']) for o in cfg['objects']]
        self.camera=BtCamera(320,240,.96,.01,1.,self.arm,11)
        p.changeVisualShape(self.objects[0],-1,rgbaColor=[1,0,0,1])

    def apply(self,frame):
        for j,q in enumerate(frame['joints']): p.resetJointState(self.arm,j,q)
        for uid,pose in zip(self.objects,frame['objects']): p.resetBasePositionAndOrientation(uid,*pose)

    def visibility(self,pose=None):
        rgb,_,mask=self.camera.get_image(pose)
        states=[p.getBasePositionAndOrientation(u) for u in self.objects[1:]]
        try:
            for u in self.objects[1:]: p.resetBasePositionAndOrientation(u,[10+u,10,10],[0,0,0,1])
            _,_,ref=self.camera.get_image(pose)
        finally:
            for u,state in zip(self.objects[1:],states): p.resetBasePositionAndOrientation(u,*state)
        visible=int((mask==self.objects[0]).sum());area=int((ref==self.objects[0]).sum())
        assert area>0 and 0<=visible<=area
        return dict(visible_pixels=visible,reference_pixels=area,occlusion=1-visible/area),rgb

    def external(self,width,height,target,distance):
        view=p.computeViewMatrixFromYawPitchRoll(target,distance,40,-28,0,2)
        proj=p.computeProjectionMatrixFOV(45,width/height,.02,3.)
        rgba=p.getCameraImage(width,height,view,proj,renderer=p.ER_TINY_RENDERER)[2]
        return np.asarray(rgba,dtype=np.uint8).reshape(height,width,4)[...,:3]
