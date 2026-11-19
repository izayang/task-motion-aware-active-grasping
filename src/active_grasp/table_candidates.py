"""Additional poses from visible part points and a supplied support plane.

NumPy only: shared by the isolated GPU worker and offline diagnostics. Known
robot vertices are in the GraspGen hand frame; no object mesh is an input.
These are proposals, never executable grasps until rescored and verified.
"""
import numpy as np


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
