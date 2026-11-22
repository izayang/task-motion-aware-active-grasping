"""Supplement original local collision hulls using the same observed depth frames.

Both experiment arms build this map; only map_mode='extended' submits its hulls.
No simulator, future view, object identity or full object geometry is queried.
"""
from pathlib import Path
import time
import xml.etree.ElementTree as ET
import numpy as np
import open3d as o3d
import rospkg
import trimesh
from scipy.spatial import ConvexHull, QhullError
from scipy.spatial.transform import Rotation
from vgn.perception import UniformTSDFVolume
from robot_helpers.spatial import Transform
from .nbv import NextBestView
from .controller import compute_convex_hull
from .checked_executor import CheckedGraspController
from .observed_support import observed_support,support_measurement_mask


def origin(element):
    matrix=np.eye(4)
    if element is not None:
        matrix[:3,3]=np.fromstring(element.get('xyz','0 0 0'),sep=' ')
        matrix[:3,:3]=Rotation.from_euler('xyz',np.fromstring(element.get('rpy','0 0 0'),sep=' ')).as_matrix()
    return matrix


class RobotSelfMask:
    """Known robot URDF and measured joints only; conservative convex self mask."""
    def __init__(self,urdf_path,padding=.01):
        self.padding=padding;self.joints=[];self.hulls=[]
        urdf_path=Path(urdf_path);tree=ET.parse(urdf_path).getroot()
        for joint in tree.findall('joint'):
            axis=joint.find('axis')
            self.joints.append(dict(name=joint.get('name'),kind=joint.get('type'),
                parent=joint.find('parent').get('link'),child=joint.find('child').get('link'),
                transform=origin(joint.find('origin')),
                axis=np.fromstring(axis.get('xyz'),sep=' ') if axis is not None else np.array([0,0,1])))
        for link in tree.findall('link'):
            for collision in link.findall('collision'):
                node=collision.find('geometry/mesh')
                if node is None:continue
                path=urdf_path.parent/node.get('filename').replace('package://','')
                mesh=trimesh.load_mesh(path,process=False)
                vertices=np.asarray(mesh.vertices)*np.fromstring(node.get('scale','1 1 1'),sep=' ')
                hull=ConvexHull(vertices)
                self.hulls.append((link.get('name'),origin(collision.find('origin')),
                    vertices.min(axis=0),vertices.max(axis=0),hull.equations))

    def transforms(self,q):
        positions={f'panda_joint{i+1}':float(value) for i,value in enumerate(q[:7])}
        # Observation phase is open-hand, unchanged original controller behavior.
        positions.update(panda_finger_joint1=.04,panda_finger_joint2=.04)
        result={'panda_link0':np.eye(4)};pending=list(self.joints)
        while pending:
            progressed=False
            for joint in list(pending):
                if joint['parent'] not in result:continue
                motion=np.eye(4);value=positions.get(joint['name'],0.)
                if joint['kind']=='revolute':motion[:3,:3]=Rotation.from_rotvec(joint['axis']*value).as_matrix()
                elif joint['kind']=='prismatic':motion[:3,3]=joint['axis']*value
                result[joint['child']]=result[joint['parent']]@joint['transform']@motion
                pending.remove(joint);progressed=True
            if not progressed:raise ValueError('Disconnected robot URDF')
        return result

    def mask(self,points,q):
        result=np.zeros(len(points),bool);transforms=self.transforms(q)
        for link,offset,lo,hi,equations in self.hulls:
            transform=transforms[link]@offset
            local=(points-transform[:3,3])@transform[:3,:3]
            indices=np.flatnonzero((local>=lo-self.padding).all(axis=1)&
                                  (local<=hi+self.padding).all(axis=1)&~result)
            if len(indices):
                inside=(local[indices]@equations[:,:3].T+equations[:,3]<=self.padding).all(axis=1)
                result[indices[inside]]=True
        return result


def fuse_world_depth(volume, world_origin, rays, img, pose, q, intrinsic, self_mask):
    points=(rays*img[...,None]).reshape(-1,3)@pose.rotation.as_matrix().T+pose.translation
    valid=((img.ravel()>0)&np.isfinite(img.ravel())&
        (points>=world_origin).all(axis=1)&(points<=world_origin+.6).all(axis=1))
    indices=np.flatnonzero(valid)
    removed=self_mask.mask(points[indices],q)
    valid[indices[removed]]=False
    masked=np.where(valid.reshape(img.shape),img,0).astype(np.float32)
    volume.integrate(masked,intrinsic,pose.inv()*Transform.from_translation(world_origin))
    return points,int(removed.sum())


class ExpandedMapNBV(NextBestView):
    support_mode='observed_patch'
    def __init__(self):
        super().__init__()
        path=Path(rospkg.RosPack().get_path('active_grasp'))/'assets/franka/panda_arm_hand.urdf'
        self.self_mask=RobotSelfMask(path)

    def activate(self,bbox,view_sphere):
        super().activate(bbox,view_sphere)
        self.world_origin=np.r_[bbox.center[:2]-.3,bbox.min[2]-.05]
        self.world_tsdf=UniformTSDFVolume(.6,80)  # Same 7.5mm voxels and 30mm truncation.
        self.depth_frames=[];self.camera_frames=[];self.joint_frames=[]
        self.map_times=[];self.self_removed=[];self.extra_meshes=[]
        self.support_points=np.empty((0,3))
        v,u=np.indices((self.intrinsic.height,self.intrinsic.width))
        self.rays=np.stack([(u-self.intrinsic.cx)/self.intrinsic.fx,
            (v-self.intrinsic.cy)/self.intrinsic.fy,np.ones_like(u)],axis=-1)

    def integrate(self,img,x,q):
        super().integrate(img,x,q)  # Unmodified author local TSDF/VGN/grasp selection.
        start=time.monotonic()
        points,removed=fuse_world_depth(self.world_tsdf,self.world_origin,self.rays,img,x,q,
                                      self.intrinsic,self.self_mask)
        # The support must not inherit the finite auxiliary TSDF's crop: a
        # target near one edge shifts that crop away from already visible table.
        support_valid=support_measurement_mask(img,points,self.bbox.min[2])
        support=points[support_valid]
        if len(support):
            support=support[~self.self_mask.mask(support,q)]
            cloud=o3d.geometry.PointCloud(o3d.utility.Vector3dVector(np.r_[self.support_points,support]))
            self.support_points=np.asarray(cloud.voxel_down_sample(.0075).points).copy()
        self.map_times.append(time.monotonic()-start);self.self_removed.append(removed)
        self.depth_frames.append(img.copy());self.camera_frames.append(x.as_matrix());self.joint_frames.append(q.copy())

    def build_extra_hulls(self):
        start=time.monotonic()
        cloud=self.world_tsdf.get_scene_cloud()
        cloud=cloud.transform(Transform.from_translation(self.world_origin).as_matrix())
        points=np.asarray(cloud.points)
        local_min=self.T_base_task.translation;local_max=local_min+.3
        outside=np.any((points<local_min)|(points>local_max),axis=1)
        # Keep the existing object-hull construction unchanged. Supplement its
        # missing support surface separately, using the same observed cloud.
        mask=outside&(points[:,2]>self.bbox.min[2]+.015)
        extra=cloud.select_by_index(np.flatnonzero(mask))
        labels=np.asarray(extra.cluster_dbscan(eps=.02,min_points=12)) if len(extra.points) else np.array([],int)
        meshes=[];rejected=[]
        for label in sorted(set(labels)-{-1}):
            segment=extra.select_by_index(np.flatnonzero(labels==label))
            try:
                mesh=compute_convex_hull(segment)
                meshes.append((f'extended_{label}',mesh))
            except (RuntimeError,QhullError) as exc:rejected.append(str(exc))
        support_mesh,support_log=observed_support(self.support_points,self.bbox.min[2])
        support_log['enabled']=self.support_mode=='observed_patch'
        if self.support_mode not in ('legacy','observed_patch'):
            raise ValueError(self.support_mode)
        if support_mesh is not None and support_log['enabled']:
            meshes.append(('support_extended',support_mesh))
        self.extra_meshes=meshes
        return dict(world_origin=self.world_origin.tolist(),world_length_m=.6,voxel_size_m=.0075,
            world_points=len(points),outside_local_points=int(mask.sum()),extra_hulls=len(meshes),
            build_wall_s=time.monotonic()-start,integration_wall_s=sum(self.map_times),
            self_masked_pixels=sum(self.self_removed),discarded_clusters=rejected,
            support_patch=support_log)


class ExpandedMapController(CheckedGraspController):
    def __init__(self,policy):
        super().__init__(policy);self.execution_mode='checked';self.map_mode='local'

    def create_collision_scene(self):
        try:
            super().create_collision_scene()
        except RuntimeError:
            if len(self.policy.tsdf.get_scene_cloud().points) >= 3:
                raise
            # The local TSDF may have no triangulatable support in a heavily
            # occluded frame. Keep building the wider map from actual depth.
            self.hulls = []
            self.executor_log['local_map_status'] = 'too_few_points_for_plane'
        except ValueError as error:
            if str(error) != 'zero-size array to reduction operation maximum which has no identity':
                raise
            # The support plane was added, but no points remained for DBSCAN.
            self.executor_log['local_map_status'] = 'support_only'
        self.executor_log['expanded_map']=self.policy.build_extra_hulls()
        self.executor_log['map_mode']=self.map_mode
        if self.map_mode=='extended':
            for name,mesh in self.policy.extra_meshes:self.add_collision_mesh(name,mesh)
