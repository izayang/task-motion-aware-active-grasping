"""Additional poses from visible part points and a supplied support plane.

NumPy only: shared by the isolated GPU worker and offline diagnostics. Known
robot vertices are in the GraspGen hand frame; no object mesh is an input.
These are proposals, never executable grasps until rescored and verified.
"""
import numpy as np


def refine_contacts(points, labels, allowed, parents, scores, table, palm, fingers):
    """Propose approach changes around observed bilateral contacts.

    For each orientation, solve the intersection of the two pad-depth
    intervals and the known-plane clearance inequalities. This changes a
    proposal's position and orientation together, rather than translating it
    away from the table and losing its contacts. Up to eight diverse parents
    and 160 new poses are used. Outputs still require the SAME neural score,
    part checks, fixed-pose observation history, IK and execution checks.
    """
    from scipy.spatial.transform import Rotation
    # Worker imports this file as a standalone numerical module; ROS-side
    # tests import it as part of the active_grasp package.
    if __package__:
        from .graspgen_geometry import contact_evidence
        from .direction_diversity import diverse_order
    else:
        from graspgen_geometry import contact_evidence
        from direction_diversity import diverse_order
    parents=np.asarray(parents).reshape(-1,4,4)
    if not len(parents):return np.empty((0,4,4)),[]
    evidence=contact_evidence(points,labels,parents,allowed)
    ids=[i for i,e in enumerate(evidence) if e['compatible'] and scores[i]>=.4]
    # Prefer parents that already require less correction against the plane.
    _,shifts=project_above_table(parents,table,palm,fingers)
    priorities=np.asarray(scores)-10*shifts
    order=diverse_order(parents[ids],priorities[ids]) if ids else []
    ids=[ids[i] for i in order[:8]]
    turns=[np.eye(3)]+[Rotation.from_euler(axis,deg,degrees=True).as_matrix()
        for axis,angles in [('x',[-60,-45,-30,-15,15,30,45,60]),('y',[-15,15])] for deg in angles]
    per_parent=[]
    for i in ids:
        parent=parents[i];pair=evidence[i]['points'];mid=pair.mean(axis=0)
        rotations=[parent[:3,:3]@turn for turn in turns]
        closing=pair[1]-pair[0];closing[2]=0.
        if np.linalg.norm(closing)>.003:
            closing/=np.linalg.norm(closing);approach=np.array([0.,0.,-1.])
            top=np.stack([closing,np.cross(approach,closing),approach],axis=1)
            rotations.extend([top@Rotation.from_euler('x',deg,degrees=True).as_matrix()
                              for deg in (-15,0,15)])
        generated=[]
        for r in rotations:
            local=(pair-mid)@r
            if abs(local[:,0]).max()>=.04 or abs(local[:,1]).max()>=.01:continue
            lo=.0801-local[:,2].min();hi=.1119-local[:,2].max()
            vertical=r[2].copy()
            if r[0,1]>0:vertical[:2]*=-1 # Same executor symmetry as project_above_table.
            slope=-r[2,2]
            for vertices,clearance in ((palm,.002),(fingers,.0005)):
                rhs=table+clearance-mid[2]-(vertices@vertical).min()
                if slope>1e-6:lo=max(lo,rhs/slope)
                elif slope< -1e-6:hi=min(hi,rhs/slope)
                elif rhs>0:hi=-np.inf
            if hi<=lo:continue
            for depth in (lo+.25*(hi-lo),(lo+hi)/2,lo+.75*(hi-lo)):
                pose=np.eye(4);pose[:3,:3]=r;pose[:3,3]=mid-r[:,2]*depth
                if np.linalg.norm(pose[:3,3]-parent[:3,3])<=.08:generated.append(pose)
        per_parent.append(generated)
    # Round-robin parents prevents the first parent's dense rotations from
    # filling the complete proposal budget. Existing candidates are retained.
    poses=[group[j] for j in range(max(map(len,per_parent),default=0))
           for group in per_parent if j<len(group)]
    poses=np.asarray(poses).reshape(-1,4,4)
    checks=contact_evidence(points,labels,poses,allowed)
    poses=poses[[i for i,e in enumerate(checks) if e['compatible']]][:160]
    return poses.astype(np.float32),['observed_contact_refined']*len(poses)


def project_above_table(poses, table, palm, fingers):
    poses=np.asarray(poses,dtype=float).reshape(-1,4,4).copy()
    if not len(poses):return poses,np.empty(0)
    vertical=poses[:,2,:3].copy()
    # Mirror the executor's parallel-jaw camera-forward symmetry.
    vertical[poses[:,0,1]>0.,:2]*=-1.
    palm_z=(np.asarray(palm)[None,:,:]*vertical[:,None,:]).sum(axis=2).min(axis=1)+poses[:,2,3]
    finger_z=(np.asarray(fingers)[None,:,:]*vertical[:,None,:]).sum(axis=2).min(axis=1)+poses[:,2,3]
    shift=np.maximum.reduce([table+.002-palm_z,table+.0005-finger_z,np.zeros(len(poses))])
    poses[:,2,3]+=shift
    return poses,shift


def propose(points, labels, allowed, old, table, palm, fingers):
    selected=np.asarray(points)[np.isin(labels,allowed)]
    if len(selected)<12 or np.quantile(selected[:,2],.9)>table+.05:
        return np.empty((0,4,4)),[]
    translated,shifts=project_above_table(old,table,palm,fingers)
    keep=(shifts>.0001)&(shifts<.04)
    result=list(translated[keep]);sources=['table_translated']*len(result)
    # Farthest-point sampling includes observed edges instead of proposing
    # only through the centre line of a part's bounding box.
    anchors=[selected[np.argmin(np.linalg.norm(selected[:,:2]-selected[:,:2].mean(axis=0),axis=1))]]
    for _ in range(15):
        distances=np.min(np.linalg.norm(selected[:,None,:2]-np.asarray(anchors)[None,:,:2],axis=2),axis=1)
        if distances.max()<.006:break
        anchors.append(selected[np.argmax(distances)])
    top=[]
    for anchor in anchors:
        local=selected[np.linalg.norm(selected[:,:2]-anchor[:2],axis=1)<.02]
        height=float(np.median(local[:,2]))
        for yaw in np.linspace(0,np.pi,12,endpoint=False):
            c,s=np.cos(yaw),np.sin(yaw)
            for depth in (.09,.10,.107):
                pose=np.eye(4);pose[:3,:3]=[[c,s,0],[s,-c,0],[0,0,-1]]
                pose[:3,3]=[anchor[0],anchor[1],height+depth];top.append(pose)
    top,_=project_above_table(top,table,palm,fingers)
    result.extend(top);sources.extend(['table_observed_edge']*len(top))
    return np.asarray(result,dtype=np.float32).reshape(-1,4,4),sources
