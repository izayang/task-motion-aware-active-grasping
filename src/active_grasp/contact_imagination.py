"""Speculative opposite contacts, used ONLY to ask for a verifying view.

This is a local grasp hypothesis, not complete shape reconstruction. A sampled
GraspGen closing axis supplies a symmetry hypothesis for a partly visible pad
cross-section. Every inferred point remains separate from the observed map.
"""
import numpy as np
from scipy.spatial import cKDTree
from .corridor_observation import seen_free


def hypothesize_contacts(points, labels, poses, scores, allowed, camera_frames,
                        depth_frames, intrinsic, max_hypotheses=48):
    points=np.asarray(points);labels=np.asarray(labels)
    inferred=[];normals=[];weights=[];anchors=[]
    metadata=dict(raw_one_sided=0,rejected_known_surface=0,rejected_free=0,
                  hypothetical=True,execution_evidence=False,
                  assumption='opposite contact reflected across a generated gripper closing midplane')
    if len(points):
        tree=cKDTree(points)
        for index in np.argsort(-np.asarray(scores),kind='stable'):
            if scores[index]<.4:continue
            pose=poses[index]
            local=(points-pose[:3,3])@pose[:3,:3]
            pad=(abs(local[:,1])<.010)&(local[:,2]>.080)&(local[:,2]<.112)&(abs(local[:,0])<.040)
            negative=np.flatnonzero(pad & (local[:,0]<-.0015))
            positive=np.flatnonzero(pad & (local[:,0]>.0015))
            # Already bilateral evidence, even forbidden, is not missing data.
            if bool(len(negative))==bool(len(positive)):continue
            ids=negative if len(negative) else positive
            anchor=ids[np.argmax(abs(local[ids,0]))]
            if labels[anchor] not in allowed:continue
            metadata['raw_one_sided']+=1
            guess=local[anchor].copy();guess[0]*=-1
            world=pose[:3,:3]@guess+pose[:3,3]
            if tree.query(world)[0]<.005:
                metadata['rejected_known_surface']+=1;continue
            normal=np.sign(guess[0])*pose[:3,0]
            if any(np.linalg.norm(world-p)<.006 and np.dot(normal,n)>.9
                   for p,n in zip(inferred,normals)):continue
            inferred.append(world);normals.append(normal)
            anchors.append(points[anchor]);weights.append(float(scores[index]))
            if len(inferred)>=max_hypotheses:break
    inferred=np.asarray(inferred).reshape(-1,3);normals=np.asarray(normals).reshape(-1,3)
    weights=np.asarray(weights);anchors=np.asarray(anchors).reshape(-1,3)
    if len(inferred):
        contradicted=seen_free(inferred,camera_frames,depth_frames,intrinsic,clearance=.008)
        metadata['rejected_free']=int(contradicted.sum())
        keep=~contradicted
        inferred,normals,weights,anchors=(x[keep] for x in (inferred,normals,weights,anchors))
        weights/=max(weights.sum(),1e-12)
    metadata.update(remaining=len(inferred),anchors=anchors.tolist())
    return dict(points=inferred,normals=normals,weights=weights,
        grasp_count=len(inferred),raw_compatible_count=metadata['raw_one_sided']),metadata
