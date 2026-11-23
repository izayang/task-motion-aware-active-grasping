"""Observed contact robustness can admit a newly discovered grasp immediately.

History is evidence, not a minimum age. This geometric check is a proxy for
local capture tolerance, NOT a force-closure or physical-success certificate.
No hidden surfaces, additional views, or extra network calls are used.
"""
import time
import numpy as np
from scipy.spatial.transform import Rotation
from .fast_contact import fast_contact_evidence, fast_finger_veto
from .graspgen_geometry import to_vgn_pose,author_postprocessed_pose


def nominal_table_conflict(pose,model,prior):
    """Reuse the full-action check's gross-penetration limits at the hand goal.

    This only avoids stopping observation for an already impossible hand pose.
    It does not certify the rest of the arm or the approach trajectory.
    """
    if model is None or prior is None:return False
    hand=author_postprocessed_pose(to_vgn_pose(pose))
    hand[:3,3]-=.065*hand[:3,2]
    lo,hi=np.asarray(prior['xy_min_m']),np.asarray(prior['xy_max_m'])
    for vertices,tolerance in ((model.palm,.008),(model.fingers,.012)):
        world=vertices@hand[:3,:3].T+hand[:3,3]
        inside=((world[:,:2]>=lo)&(world[:,:2]<=hi)).all(axis=1)
        if inside.any() and prior['height_m']-world[inside,2].min()>tolerance:return True
    return False


def contact_perturbations(pose,center,translation=.003,angle_degrees=3.):
    """Six local translations plus six rotations about the contact midpoint."""
    pose=np.asarray(pose);center=np.asarray(center);samples=[]
    for axis in range(3):
        for sign in (-1,1):
            shifted=pose.copy()
            shifted[:3,3]+=sign*translation*pose[:3,axis]
            samples.append(shifted)
            rotation=Rotation.from_rotvec(sign*np.deg2rad(angle_degrees)*pose[:3,axis]).as_matrix()
            rotated=pose.copy()
            rotated[:3,:3]=rotation@pose[:3,:3]
            rotated[:3,3]=center+rotation@(pose[:3,3]-center)
            samples.append(rotated)
    return np.asarray(samples)


def observed_readiness(points,labels,row,allowed,finger_geometry=None):
    started=time.perf_counter()
    result=dict(ready=False,source='current_observed_contact_robustness',
        history_frames=len(row['history']),current_quality=float(row['score']),
        translation_probe_m=.003,rotation_probe_deg=3.,required_fraction=.75,
        patch_radius_m=.006,minimum_patch_points=3,network_calls=0)
    if row['score']<.8 or not row['evidence']['compatible']:
        result.update(reason='current_quality_or_part_evidence',wall_s=time.perf_counter()-started)
        return result
    points=np.asarray(points);contacts=np.asarray(row['evidence']['points'])
    allowed_mask=np.isin(labels,allowed)
    counts=[int(np.count_nonzero((np.linalg.norm(points-p,axis=1)<=.006)&allowed_mask)) for p in contacts]
    result['contact_patch_points']=counts
    if min(counts)<3:
        result.update(reason='sparse_contact_support',wall_s=time.perf_counter()-started)
        return result
    poses=contact_perturbations(row['pose'],contacts.mean(axis=0))
    evidence=fast_contact_evidence(points,labels,poses,allowed)
    if finger_geometry is not None:
        fast_finger_veto(finger_geometry,points,labels,poses,evidence,allowed)
    passed=[bool(e['compatible']) for e in evidence]
    fraction=float(np.mean(passed))
    result.update(ready=fraction>=.75,passed_probes=sum(passed),total_probes=len(passed),
        compatible_fraction=fraction,reason='robust_observed_contacts' if fraction>=.75 else 'contact_sensitive_to_pose_error',
        wall_s=time.perf_counter()-started)
    return result
