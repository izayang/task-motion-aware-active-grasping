"""ROS-free adapters for observed-cloud grasps. No full object model input."""
import numpy as np
from scipy.spatial.transform import Rotation


def pose_key(voxel, rotation):
    return (*voxel, *np.rint(rotation[:, 2]/.15).astype(int),
            *np.rint(abs(rotation[:, 1])/.15).astype(int))


def to_vgn_pose(pose):
    """GraspGen hand/closing-X -> author raw grasp/closing-Y.

    Author execution advances raw pose by 10 mm, then offsets 65 mm back
    to the hand. Compensate that advance so the physical hand pose matches.
    """
    result=np.asarray(pose,dtype=float).copy()
    result[:3,:3]=pose[:3,:3]@Rotation.from_euler('z',-90,degrees=True).as_matrix()
    result[:3,3]=pose[:3,3]+pose[:3,2]*.055
    return result


def author_postprocessed_pose(raw):
    """Exactly mirror author's camera-forward symmetry and 10mm advance."""
    pose=np.asarray(raw).copy()
    if pose[0,0]<0:
        pose[:3,:3]=pose[:3,:3]@Rotation.from_euler('z',np.pi).as_matrix()
    pose[:3,3]+=.01*pose[:3,2]
    return pose


def contact_evidence(points,labels,poses,allowed):
    """Pad-volume extrema proxy, not a guarantee of physical closure.

    All visible part labels compete; no nearest-allowed-only reassignment.
    Gripper pad approximated by |y|<10mm, z in (80,112)mm, |x|<40mm.
    """
    records=[]
    for pose in poses:
        local=(points-pose[:3,3])@pose[:3,:3]
        ids=np.flatnonzero((abs(local[:,1])<.010)&(local[:,2]>.080)
                          &(local[:,2]<.112)&(abs(local[:,0])<.040))
        entry=dict(compatible=False,width=0.,points=np.zeros((2,3)),labels=[0,0])
        if len(ids)>1:
            a,b=ids[np.argmin(local[ids,0])],ids[np.argmax(local[ids,0])]
            width=float(local[b,0]-local[a,0]);parts=labels[[a,b]]
            entry.update(width=width,points=points[[a,b]],labels=parts.tolist(),
                compatible=bool(local[a,0]<0<local[b,0] and .003<width<.08
                                and np.isin(parts,allowed).all()))
        records.append(entry)
    return records


def same_pose(a,b,translation=.008,angle_degrees=15):
    if np.linalg.norm(a[:3,3]-b[:3,3])>translation:return False
    # Parallel jaws are symmetric under a 180-degree approach-axis rotation.
    approach=np.dot(a[:3,2],b[:3,2])
    closing=abs(np.dot(a[:3,0],b[:3,0]))
    return min(approach,closing)>=np.cos(np.deg2rad(angle_degrees))


def stable_near_best(candidates,gap=None,allow_evidence_ready=False,allow_blocked_history=False):
    """A worse old pose must not preempt a materially better current pose.

    Applies to the same IK-feasible candidate set, not unreachable hypotheses.
    Native quality and fixed-pose history are not modified by this selection.
    """
    if allow_evidence_ready:
        candidates = [c for c in candidates if not c.get('known_endpoint_blocked', False)
                      or (allow_blocked_history and c['history_stable'])]
    stable=[c for c in candidates if c['history_stable'] or (allow_evidence_ready and c.get('evidence_ready',False))]
    if gap is None or not candidates:return stable
    best=max(c['priority'] for c in candidates)
    return [c for c in stable if c['priority']>=best-gap]


class CandidateMemory:
    """Fixed world poses re-scored each frame; 12 nonzero, mean>.8 by default.

    New near-duplicate samples cannot inherit old evidence for a moved pose.
    Cached poses are re-evaluated on CURRENT accumulated observed geometry.
    """
    def __init__(self,window=12,threshold=.8,capacity=64,priority_fn=None,accelerated=False,
                 direction_reserve=0):
        self.window=window;self.threshold=threshold;self.capacity=capacity
        self.accelerated=accelerated
        self.direction_reserve=direction_reserve
        self.priority_fn=priority_fn or (lambda pose,score:float(score))
        self.records=[];self.next_id=0

    def update(self,old_scores,old_evidence,new_poses,new_scores,new_evidence):
        for row,score,evidence in zip(self.records,old_scores,old_evidence):
            row['history']=(row['history']+[float(score) if evidence['compatible'] else 0.])[-self.window:]
            row.update(score=float(score),evidence=evidence,
                       priority=float(self.priority_fn(row['pose'],float(score))))
        # A pose with incompatible contact evidence is immediately ineligible.
        self.records=[r for r in self.records if any(r['history'][-4:])]
        eligible=[i for i,score in enumerate(new_scores) if score>=.4 and new_evidence[i]['compatible']]
        priorities={i:float(self.priority_fn(new_poses[i],float(new_scores[i]))) for i in eligible}
        ordered=sorted(eligible,key=lambda i:-priorities[i])
        if self.direction_reserve:
            from .direction_diversity import diverse_order,approach_group
            order=diverse_order([new_poses[i] for i in eligible],
                                [priorities[i] for i in eligible],self.direction_reserve)
            ordered=[eligible[i] for i in order]
            # Fixed poses/history do not change during this insertion pass.
            # Cache them once instead of recomputing 4 x 64 angles per proposal.
            groups={r['id']:approach_group(r['pose']) for r in self.records}
            counts={g:sum(v==g for v in groups.values()) for g in range(4)}
            unstable={r['id'] for r in self.records if not self.stable(r)}
        for index in ordered:
            score=float(new_scores[index]);pose=new_poses[index];evidence=new_evidence[index]
            if score<.4 or not evidence['compatible']:continue
            if self.accelerated and self.records:
                pool=np.asarray([r['pose'] for r in self.records])
                close=np.linalg.norm(pool[:,:3,3]-pose[:3,3],axis=1)<=.008
                approach=pool[:,:3,2]@pose[:3,2]
                closing=abs(pool[:,:3,0]@pose[:3,0])
                duplicate=bool(np.any(close & (np.minimum(approach,closing)>=np.cos(np.deg2rad(15)))))
            else:duplicate=any(same_pose(pose,r['pose']) for r in self.records)
            if duplicate:continue
            if self.direction_reserve:group=approach_group(pose)
            if len(self.records)>=self.capacity:
                replaceable=[r for r in self.records if r['id'] in unstable] if self.direction_reserve else [r for r in self.records if not self.stable(r)]
                reserved=False
                if self.direction_reserve:
                    spare=[r for r in replaceable if groups[r['id']]!=group
                           and counts[groups[r['id']]]>self.direction_reserve]
                    if counts[group]<self.direction_reserve and spare:
                        # A reserved slot must come from a different, plentiful
                        # family. Replacing its own weaker member adds no slot.
                        replaceable=spare;reserved=True
                    else:
                        replaceable=[r for r in replaceable if groups[r['id']]==group
                                     or counts[groups[r['id']]]>self.direction_reserve]
                weakest=min(replaceable,key=lambda r:r['priority'],default=None)
                if weakest is None or (not reserved and priorities[index]<=weakest['priority']+.05):continue
                self.records.remove(weakest)
                if self.direction_reserve:
                    counts[groups.pop(weakest['id'])]-=1
                    unstable.discard(weakest['id'])
            self.records.append(dict(id=self.next_id,pose=pose.copy(),score=score,
                                     priority=priorities[index],history=[score],evidence=evidence))
            if self.direction_reserve:
                groups[self.next_id]=group;counts[group]+=1
                if not self.stable(self.records[-1]):unstable.add(self.next_id)
            self.next_id+=1

    def stable(self,row):
        h=row['history']
        return bool(len(h)==self.window and min(h)>0 and np.mean(h)>self.threshold and row['evidence']['compatible'])
