"""Task-compatible contact observation utility, using observed data only.

Adaptation of Arruda et al. (2017), Sec. III-B, Eqs. 2--6: prioritize
improving observation of predicted contacts. VGN supplies two-finger contact
hypotheses, not the paper's learned dexterous contact model. Visibility uses
the observed scene cloud; unknown geometry is NOT certified free space.
"""
import numpy as np
from scipy.spatial.transform import Rotation


def contact_hypotheses(prediction, voxel_size, task_to_base, bbox_min,
                       bbox_max, task, threshold=.2, max_grasps=24):
    """Lower-confidence hypotheses guide sensing, never authorize execution.

    VGN's closing axis is local y and its fingers extend along local z.
    Contact centers are approximated at 4 cm finger depth and +/- width/2.
    Spatial NMS limits duplicate hypotheses; no simulator geometry or IK.
    """
    ids = np.argwhere(prediction.qual > threshold)
    empty = dict(points=np.empty((0,3)), normals=np.empty((0,3)),
                 weights=np.empty(0), grasp_count=0, raw_compatible_count=0)
    if not len(ids):
        return empty
    rot = Rotation.from_quat(prediction.rot[:,ids[:,0],ids[:,1],ids[:,2]].T).as_matrix()
    rot = np.asarray(task_to_base)[:3,:3] @ rot
    centers = ids*voxel_size @ np.asarray(task_to_base)[:3,:3].T + np.asarray(task_to_base)[:3,3]
    quality = prediction.qual[tuple(ids.T)]
    width = prediction.width[tuple(ids.T)]*voxel_size
    tips = centers + .05*rot[:,:,2]
    angles = np.rad2deg(np.arccos(np.clip(-rot[:,2,2],-1,1)))
    if task == 'unconstrained':
        direction = np.ones(len(angles), dtype=bool)
    elif task == 'top':
        direction = angles <= 30
    elif task == 'side':
        direction = (angles >= 60) & (angles <= 120)
    else:
        raise ValueError(task)
    eligible = np.flatnonzero(direction & (width >= .005) & (width <= .08)
        & (tips > bbox_min).all(axis=1) & (tips < bbox_max).all(axis=1))
    selected = []
    for i in eligible[np.argsort(-quality[eligible],kind='stable')]:
        # Compare centers AND closing directions: keep distinct orientations.
        if any(np.linalg.norm(centers[i]-centers[j]) < .015 and
               abs(np.dot(rot[i,:,1],rot[j,:,1])) > .9 for j in selected):
            continue
        selected.append(i)
        if len(selected) >= max_grasps:
            break
    if not selected:
        return empty
    selected=np.asarray(selected)
    closing=rot[selected,:,1]
    mid=centers[selected]+.04*rot[selected,:,2]
    points=np.stack([mid+width[selected,None]/2*closing,
                     mid-width[selected,None]/2*closing],axis=1).reshape(-1,3)
    normals=np.stack([closing,-closing],axis=1).reshape(-1,3)
    weights=np.repeat(quality[selected],2)
    weights=weights/weights.sum()
    return dict(points=points,normals=normals,weights=weights,
                grasp_count=len(selected),raw_compatible_count=len(eligible))


def alignment(camera, points, normals):
    """Front-on viewing has value 1, grazing/back-facing has value 0."""
    rays=np.asarray(camera)-points
    rays=rays/np.maximum(np.linalg.norm(rays,axis=1,keepdims=True),1e-9)
    return np.clip(np.sum(normals*rays,axis=1),0.,1.)


def project(points, pose, intrinsic):
    local=(points-pose[:3,3]) @ pose[:3,:3]
    z=local[:,2]
    uv=local[:,:2]/np.maximum(z[:,None],1e-9)
    uv=uv*np.array([intrinsic['fx'],intrinsic['fy']])+np.array([intrinsic['cx'],intrinsic['cy']])
    valid=(z>.02) & (uv[:,0]>=0) & (uv[:,0]<intrinsic['width']) & (uv[:,1]>=0) & (uv[:,1]<intrinsic['height'])
    return uv,z,valid


def observed_quality(points, normals, camera_frames, depth_frames, intrinsic,
                     tolerance=.015):
    """Best quality confirmed by an actual past depth observation.

    A hypothesis projected into free space or behind measured depth is not
    credited as observed. Depth evidence is used only for already taken views.
    """
    best=np.zeros(len(points))
    for pose,depth in zip(camera_frames,depth_frames):
        pose=np.asarray(pose)
        uv,z,valid=project(points,pose,intrinsic)
        ids=np.flatnonzero(valid)
        if not len(ids):
            continue
        xy=uv[ids].astype(int)
        measured=depth[xy[:,1],xy[:,0]]
        confirmed=(measured>0) & np.isfinite(measured) & (np.abs(measured-z[ids])<=tolerance)
        quality=alignment(pose[:3,3],points,normals)
        ids=ids[confirmed]
        best[ids]=np.maximum(best[ids],quality[ids])
    return best


def predicted_visibility(camera, points, observed_cloud, radius=.01,
                         endpoint_margin=.02):
    """Known surface within a ray tube blocks the target; behind it does not.

    The finite segment excludes the target's own contact neighborhood. This
    is a partial-map visibility estimate, not a collision safety test.
    """
    visible=np.ones(len(points),dtype=bool)
    if not len(observed_cloud):
        return visible
    relative=observed_cloud-np.asarray(camera)
    norm2=np.sum(relative*relative,axis=1)
    for i,point in enumerate(points):
        ray=point-camera
        length=np.linalg.norm(ray)
        if length<.02:
            visible[i]=False
            continue
        t=relative @ (ray/length)
        perp2=np.maximum(norm2-t*t,0.)
        visible[i]=not np.any((t>.02)&(t<length-endpoint_margin)&(perp2<radius**2))
    return visible


def contact_utilities(hypotheses, views, observed_cloud, camera_frames,
                      depth_frames, intrinsic):
    points,normals,weights=(hypotheses[k] for k in ('points','normals','weights'))
    if not len(points):
        return np.zeros(len(views)),dict(hypothesis_count=0,fallback='no_task_hypothesis')
    prior=observed_quality(points,normals,camera_frames,depth_frames,intrinsic)
    gains=[];visible_counts=[];qualities=[]
    for pose in views:
        _,_,in_frame=project(points,pose,intrinsic)
        visible=in_frame & predicted_visibility(pose[:3,3],points,observed_cloud)
        quality=alignment(pose[:3,3],points,normals)
        improvement=np.maximum(quality-prior,0.)*visible
        gains.append(float(weights @ improvement))
        visible_counts.append(int(visible.sum()))
        qualities.append(float(weights @ (quality*visible)))
    return np.asarray(gains),dict(hypothesis_count=hypotheses['grasp_count'],
        raw_compatible_hypotheses=hypotheses['raw_compatible_count'],
        points=points.tolist(),normals=normals.tolist(),weights=weights.tolist(),
        best_observed_quality=prior.tolist(),predicted_visible_contacts=visible_counts,
        predicted_contact_quality=qualities,
        fallback=None if max(gains)>1e-9 else 'no_predicted_contact_improvement')


def combine_information(geometry, contacts, task_weight=.8):
    """80% contact information + 20% geometry; no movement-cost term.

    Normalize over this shared IK-filtered view set. Subsequent hard path
    feasibility filtering cannot turn an infeasible view into an action.
    If no contact improvement is predicted, use geometric exploration.
    """
    geometry=np.asarray(geometry,float);contacts=np.asarray(contacts,float)
    g=geometry/max(float(geometry.sum()),1e-12)
    if contacts.sum()<=1e-9:
        return g
    return (1-task_weight)*g+task_weight*contacts/contacts.sum()
