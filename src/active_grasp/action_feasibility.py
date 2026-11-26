"""Small-budget action checks from observed points and a declared table.

No simulator state or hidden object mesh. Only the robot's known collision
meshes are loaded. Sampling is a practical check, not a continuous certificate.
"""
import time
import xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
import trimesh
from .observed_motion_selection import occupied_counts


def plane_penetrations(names, vertices, matrices, prior):
    height=float(prior['height_m']);lo=np.asarray(prior['xy_min_m']);hi=np.asarray(prior['xy_max_m'])
    result={}
    for name,mesh,m in zip(names,vertices,matrices):
        world=mesh@m[:3,:3].T+m[:3,3]
        mask=((world[:,:2]>=lo)&(world[:,:2]<=hi)).all(axis=1)
        if mask.any():result[name]=max(0.,height-float(world[mask,2].min()))
    return result


class ActionFeasibility:
    def __init__(self,model):
        self.model=model
        urdf=Path(__file__).resolve().parents[2]/'assets/franka/panda_arm_hand.urdf'
        vertices=[]
        for link in ET.parse(urdf).getroot().findall('link'):
            for collision in link.findall('collision'):
                mesh=collision.find('geometry/mesh')
                if mesh is not None:
                    path=urdf.parent/mesh.get('filename').replace('package://','')
                    v=np.asarray(trimesh.load_mesh(path,process=False).vertices)
                    vertices.append(v*np.fromstring(mesh.get('scale','1 1 1'),sep=' '))
        self.vertices=vertices
        self.deep_equations=model.equations.copy()
        self.deep_equations[:,3]+=.005
        self.arm_indices=[i for i,n in enumerate(model.names) if n.startswith('panda_link')]
        self.hand_indices=[i for i,n in enumerate(model.names) if n=='panda_hand' or 'finger' in n]

    def state_components(self,cloud,q,prior):
        model=self.model;tf=model.robot.transforms(q)
        matrices=np.asarray([tf[n]@offset for n,offset,*_ in model.robot.hulls])
        deep=occupied_counts(np.asarray(cloud,dtype=np.float64),matrices,
                             self.deep_equations,model.offsets,model.bounds)
        plane=plane_penetrations(model.names,self.vertices,matrices,prior)
        return int(deep[self.arm_indices].sum()),int(deep[self.hand_indices].sum()),plane

    def state(self,cloud,q,prior):
        arm,_,plane=self.state_components(cloud,q,prior)
        return arm,plane

    def warmup(self):
        self.state(np.array([[10.,10.,10.]]),[0.,-1.39,0.,-2.36,0.,1.57,.79],
                   dict(height_m=.2,xy_min_m=[.2,-.3],xy_max_m=[.8,.3]))

    def evaluate(self,cloud,trajectories,prior):
        start=time.monotonic();samples=[];max_depth={};max_arm=0;max_pregrasp_hand=0;pregrasp_endpoint_hand=0
        for stage,traj in trajectories.items():
            qs=np.asarray([p.positions for p in traj.joint_trajectory.points])
            distances=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(qs,axis=0),axis=1))]
            count=min(24,max(2,int(np.ceil(distances[-1]/.15))+1))
            states=qs[:1] if distances[-1]<1e-9 else np.stack([
                np.interp(np.linspace(0,distances[-1],count),distances,qs[:,i]) for i in range(qs.shape[1])],axis=1)
            for q in states:
                arm,hand,plane=self.state_components(cloud,q,prior);max_arm=max(max_arm,arm)
                # The transit to a point 6 cm before contact must account for
                # the open hand too. Final approach contact remains separate.
                if stage=='pre':
                    max_pregrasp_hand=max(max_pregrasp_hand,hand)
                    pregrasp_endpoint_hand=hand
                for name,depth in plane.items():max_depth[name]=max(max_depth.get(name,0.),depth)
                samples.append(dict(stage=stage,q=q.tolist(),deep_arm_points=arm,
                    deep_hand_points=hand,table_penetration_m=plane))
        # Gross intersections only; small finger/table contact is not vetoed.
        ratios={n:d/(.012 if 'finger' in n else .008) for n,d in max_depth.items()}
        table=max(ratios.values(),default=0.)
        return dict(gross_table_blocked=table>1.,observed_arm_overlap=max_arm>=8,
                    pregrasp_hand_blocked=max_pregrasp_hand>=8,
                    pregrasp_deep_hand_points=max_pregrasp_hand,
                    pregrasp_endpoint_hand_points=pregrasp_endpoint_hand,
                    table_severity=float(table),deep_arm_points=max_arm,
                    table_penetration_m=max_depth,samples=samples,wall_s=time.monotonic()-start,
                    source='observed_world_points_and_declared_finite_table',
                    unknown_space_blocked=False,continuous_certificate=False)
