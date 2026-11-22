"""Contact prediction from the known robot finger, never hidden object geometry.

The old pad box covered only the fingertip. This lookup also includes the
proximal finger surface: an observed forbidden part there can contact first.
"""
from pathlib import Path
import numpy as np
import trimesh


class FingerContactGeometry:
    def __init__(self,mesh_path=None,resolution=.001):
        if mesh_path is None:
            root=Path(__file__).resolve().parents[2]
            mesh_path=root/'assets/franka/meshes/collision/finger.obj'
        mesh=trimesh.load(mesh_path,process=False)
        # Panda hand coordinates -> GraspGen coordinates, positive-closing-X finger.
        vertices=np.c_[mesh.vertices[:,1],-mesh.vertices[:,0],mesh.vertices[:,2]+.0584]
        tri=vertices[mesh.faces]
        self.resolution=resolution
        self.origin=np.floor(vertices[:,1:].min(axis=0)/resolution)*resolution
        size=np.ceil((vertices[:,1:].max(axis=0)-self.origin)/resolution).astype(int)+1
        ij=np.indices(size).reshape(2,-1).T;queries=self.origin+ij*resolution
        offsets=np.full(len(queries),np.inf)
        for t in tri:
            a,b,c=t[:,1:];matrix=np.stack([b-a,c-a],axis=1)
            if abs(np.linalg.det(matrix))<1e-12:continue
            uv=(queries-a)@np.linalg.inv(matrix).T
            inside=(uv[:,0]>=-1e-6)&(uv[:,1]>=-1e-6)&(uv.sum(axis=1)<=1+1e-6)
            x=t[0,0]+uv[:,0]*(t[1,0]-t[0,0])+uv[:,1]*(t[2,0]-t[0,0])
            offsets[inside]=np.minimum(offsets[inside],x[inside])
        self.offsets=offsets.reshape(size);self.mesh_path=str(mesh_path)

    def inner_offset(self,y,z):
        indices=np.rint((np.c_[y,z]-self.origin)/self.resolution).astype(int)
        inside=(indices>=0).all(axis=1)&(indices<self.offsets.shape).all(axis=1)
        result=np.full(len(indices),np.inf)
        result[inside]=self.offsets[tuple(indices[inside].T)]
        return result

    def evidence(self,points,labels,poses,allowed):
        records=[]
        for pose in poses:
            local=(points-pose[:3,3])@pose[:3,:3]
            entry=dict(compatible=False,width=0.,points=np.zeros((2,3)),labels=[0,0],
                       source='known_finger_mesh_first_contact')
            sides=[];parts=[];all_allowed=True;width=0.
            for sign in (-1,1):
                offset=self.inner_offset(sign*local[:,1],local[:,2])
                contact_q=sign*local[:,0]-offset
                ids=np.flatnonzero((contact_q>.0015)&(contact_q<.040))
                if not len(ids):continue
                chosen=ids[np.argmax(contact_q[ids])]
                simultaneous=ids[contact_q[ids]>=contact_q[chosen]-.001]
                all_allowed &= bool(np.isin(labels[simultaneous],allowed).all())
                sides.append(chosen);parts.append(int(labels[chosen]));width+=float(contact_q[chosen])
            if len(sides)==2:
                entry.update(compatible=bool(all_allowed and .003<width<.08),width=width,
                             points=points[sides],labels=parts)
            entry['known_forbidden_first_contact']=not all_allowed
            records.append(entry)
        return records

    def bilateral_pad_support(self, points, labels, pose, allowed):
        """Count observed handle voxels on each pad near first mesh contact."""
        local = (points - pose[:3, 3]) @ pose[:3, :3]
        permitted = np.isin(labels, allowed)
        pad = (np.abs(local[:, 1]) < .010) & (local[:, 2] > .080) & (local[:, 2] < .112)
        counts = []
        forbidden = False
        for sign in (-1, 1):
            offset = self.inner_offset(sign * local[:, 1], local[:, 2])
            opening = sign * local[:, 0] - offset
            possible = (opening > .0015) & (opening < .040)
            first = possible.copy()
            if possible.any():
                first &= opening >= opening[possible].max() - .001
            forbidden |= bool(np.any(first & ~permitted))
            counts.append(int(np.count_nonzero(first & pad & permitted)))
        return dict(pad_voxels=counts, forbidden=forbidden, passed=min(counts) >= 3 and not forbidden)

    def veto_known_forbidden(self,points,labels,poses,evidence,allowed):
        """Keep the original bilateral rule; veto only observed contradictions."""
        indices=[i for i,e in enumerate(evidence) if e['compatible']]
        checks=self.evidence(points,labels,[poses[i] for i in indices],allowed)
        rejected=0
        for i,check in zip(indices,checks):
            evidence[i]['finger_mesh_forbidden']=check['known_forbidden_first_contact']
            if check['known_forbidden_first_contact']:
                evidence[i]['compatible']=False;rejected+=1
        return rejected
