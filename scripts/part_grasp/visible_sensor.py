"""SIMULATOR-SIDE ideal visible annotation. Never imported by the policy.

Assign a face label only to an actually rendered target depth pixel. Complete
meshes and object poses stay in this process, just as in an RGB-D renderer.
"""
import json
from pathlib import Path
import numpy as np
import open3d as o3d
import pybullet as p
import rospy
import trimesh
from sensor_msgs.msg import Image
from geometry_msgs.msg import PoseStamped
from robot_helpers.spatial import Transform,Rotation
from robot_helpers.ros.conversions import to_camera_info_msg,to_pose_msg

REPO=Path(__file__).resolve().parents[2]


class VisiblePartRenderer:
    def __init__(self,asset,uid):
        asset=Path(asset)
        metadata=json.loads((asset/'asset.json').read_text())
        mesh=trimesh.load(REPO / metadata['source_obj'],process=False)
        self.labels=np.load(REPO/'data/contact_regions/annotations'/f"{metadata['object_id']}.npz")['face_part_ids']
        self.scene=o3d.t.geometry.RaycastingScene()
        self.scene.add_triangles(o3d.core.Tensor(np.asarray(mesh.vertices)-metadata['source_center_m'],dtype=o3d.core.Dtype.Float32),
            o3d.core.Tensor(np.asarray(mesh.faces),dtype=o3d.core.Dtype.UInt32))
        self.uid=uid

    def label_visible(self,depth,mask,camera_pose,intrinsic):
        labels=np.zeros(depth.shape,np.uint16)
        yy,xx=np.nonzero(mask==self.uid)
        if not len(yy):return labels
        z=depth[yy,xx]
        local=np.c_[(xx-intrinsic.cx)*z/intrinsic.fx,(yy-intrinsic.cy)*z/intrinsic.fy,z]
        world=camera_pose.apply(local)
        pos,quat=p.getBasePositionAndOrientation(self.uid)
        points=(world-pos)@Rotation.from_quat(quat).as_matrix()
        answer=self.scene.compute_closest_points(o3d.core.Tensor(points,dtype=o3d.core.Dtype.Float32))
        distances=np.linalg.norm(answer['points'].numpy()-points,axis=1)
        valid=distances<.003
        labels[yy[valid],xx[valid]]=self.labels[answer['primitive_ids'].numpy()[valid]]
        return labels


def install_camera_plugin(cls):
    original_init=cls.__init__
    def init(self,*args,**kwargs):
        original_init(self,*args,**kwargs)
        self.parts_pub=rospy.Publisher('/camera/visible_parts',Image,queue_size=10)
        self.pose_pub=rospy.Publisher('/camera/exposure_pose',PoseStamped,queue_size=10)
    def update(self):
        stamp=rospy.Time.now()
        state=p.getLinkState(self.camera.body_uid,self.camera.link_id,computeForwardKinematics=1)
        pose=Transform(Rotation.from_quat(state[5]),state[4])
        _,depth,mask=self.camera.get_image(pose)
        renderer=getattr(self.camera,'visible_part_renderer',None)
        labels=(renderer.label_visible(depth,mask,pose,self.camera.intrinsic)
                if renderer is not None else np.zeros(depth.shape,np.uint16))
        if self.cam_noise:raise ValueError('This ideal-label diagnostic requires the declared noiseless camera')
        info=to_camera_info_msg(self.camera.intrinsic);info.header.frame_id=self.name+'_optical_frame';info.header.stamp=stamp
        depth_msg=self.cv_bridge.cv2_to_imgmsg((depth*1000).astype(np.uint16),encoding='16UC1');depth_msg.header=info.header
        label_msg=self.cv_bridge.cv2_to_imgmsg(labels,encoding='16UC1');label_msg.header=info.header
        pose_msg=PoseStamped();pose_msg.header.stamp=stamp;pose_msg.header.frame_id='panda_link0';pose_msg.pose=to_pose_msg(pose)
        self.info_pub.publish(info);self.parts_pub.publish(label_msg);self.pose_pub.publish(pose_msg);self.depth_pub.publish(depth_msg)
    cls.__init__=init;cls.update=update
