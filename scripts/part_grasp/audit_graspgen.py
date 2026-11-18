"""Visible-surface contact proxy for GraspGen diagnostics, NOT physical success.

The network predicts a maximally open gripper pose, not a closing width. Use
the extrema inside the approximate finger-pad closing volume as evidence.
This differs from the VGN width-based filter; cross-network candidate counts
are therefore not a controlled end-to-end comparison.
"""
import argparse
import json
from pathlib import Path
import numpy as np


def closing_volume_evidence(points, labels, grasps, allowed):
    records=[]
    for index,pose in enumerate(grasps):
        local=(points-pose[:3,3])@pose[:3,:3]
        ids=np.flatnonzero((np.abs(local[:,1])<.010)&(local[:,2]>.080)
                          &(local[:,2]<.112)&(np.abs(local[:,0])<.040))
        if len(ids)<2:continue
        a=ids[np.argmin(local[ids,0])];b=ids[np.argmax(local[ids,0])]
        width=float(local[b,0]-local[a,0])
        compatible=bool(np.isin(labels[[a,b]],allowed).all()
                        and local[a,0]<0<local[b,0] and .003<width<.08)
        records.append(dict(index=index,compatible=compatible,width=width,
                            point_indices=[int(a),int(b)],labels=labels[[a,b]].tolist()))
    return records


def main():
    p=argparse.ArgumentParser();p.add_argument('run',type=Path)
    args=p.parse_args();base=args.run.resolve()
    trials={r['global_trial']:r for r in json.loads((base/'trial_records.json').read_text())}
    for dirname in ('graspgen_replay','graspgen_part_obb_replay'):
        folder=base/'analysis'/dirname;summary=[]
        for source in sorted(folder.glob('trial_*_seed_*.npz')):
            trial=int(source.stem.split('_')[1]);seed=int(source.stem.split('_')[-1])
            saved=np.load(source)
            evidence=closing_volume_evidence(saved['points'],saved['labels'],saved['grasps'],trials[trial]['allowed_parts'])
            compatible=[x for x in evidence if x['compatible']]
            ranked=sorted(compatible,key=lambda x:-saved['scores'][x['index']])
            ids=np.array([x['index'] for x in ranked],int)
            scores=saved['scores'][ids]
            item=dict(trial=trial,seed=seed,generated=len(saved['grasps']),
                      compatible_proxy=len(ids),compatible_proxy_above_08=int((scores>=.8).sum()),
                      max_compatible_score=float(scores.max()) if len(scores) else None,
                      best_indices=ids[:10].tolist(),physical_success_evaluated=False)
            summary.append(item)
            (folder/(source.stem+'_contacts.json')).write_text(json.dumps(evidence,indent=2)+'\n')
        (folder/'contact_proxy_summary.json').write_text(json.dumps(summary,indent=2)+'\n')
        print(dirname,summary,flush=True)
    plot(base,trials)


def plot(base,trials):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig=plt.figure(figsize=(12,10))
    for column,trial in enumerate((1,5)):
        for row,dirname in enumerate(('graspgen_replay','graspgen_part_obb_replay')):
            folder=base/'analysis'/dirname
            saved=np.load(folder/f'trial_{trial:02d}_seed_1.npz')
            records=json.loads((folder/f'trial_{trial:02d}_seed_1_contacts.json').read_text())
            selected=sorted([x for x in records if x['compatible']],key=lambda x:-saved['scores'][x['index']])
            ax=fig.add_subplot(2,2,row*2+column+1,projection='3d')
            points=saved['points'];center=points.mean(axis=0)
            allowed=np.isin(saved['labels'],trials[trial]['allowed_parts'])
            xyz=(points-center)*1000
            ax.scatter(*xyz[~allowed].T,s=1,c='#b7c0ca',alpha=.23)
            ax.scatter(*xyz[allowed].T,s=3,c='#128f67',alpha=.9)
            if selected:
                best=selected[0];i=best['index'];pose=saved['grasps'][i];width=best['width']
                # Approximate closed-finger wireframe, not collision geometry.
                for sign in (-1,1):
                    local=np.array([[sign*width/2,0,.065],[sign*width/2,0,.112]])
                    world=(local@pose[:3,:3].T+pose[:3,3]-center)*1000
                    ax.plot(*world.T,c='#d86820',linewidth=3)
                local=np.array([[-width/2,0,.065],[width/2,0,.065]])
                world=(local@pose[:3,:3].T+pose[:3,3]-center)*1000
                ax.plot(*world.T,c='#d86820',linewidth=3)
                contacts=(points[best['point_indices']]-center)*1000
                ax.scatter(*contacts.T,c='#194da2',s=30)
                score=float(saved['scores'][i])
            else:score=float('nan')
            method='Diffusion proposals' if row==0 else 'Observed-part OBB proposals'
            ax.set_title(f'Mug yaw {column*90} deg | {method}\nBest contact-proxy-compatible score: {score:.3f}')
            for setter in (ax.set_xlim,ax.set_ylim,ax.set_zlim):setter(-70,70)
            ax.set_box_aspect([1,1,1]);ax.view_init(elev=23,azim=30+column*90)
            ax.set_xlabel('x (mm)');ax.set_ylabel('y (mm)');ax.set_zlabel('z (mm)')
    fig.suptitle('Same recorded visible surfaces, seed 1 | green: allowed handle | orange: predicted grasp\nOffline candidate preview only: no IK, approach, closure or lift has been executed',fontsize=13)
    fig.tight_layout(rect=[0,0,1,.93])
    fig.savefig(base/'analysis/graspgen_candidate_diagnosis.png',dpi=150)
    plt.close(fig)


if __name__=='__main__':main()
