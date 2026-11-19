"""Reconstruct exactly the saved visible-label observation history, offline."""
import argparse
import json
from pathlib import Path
from types import SimpleNamespace
import numpy as np
from active_grasp.part_task import ObservedPartMap


def main():
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('batch',type=Path)
    ap.add_argument('--trials',nargs='+',type=int,required=True);args=ap.parse_args();b=args.batch
    rows={r['global_trial']:r for r in json.loads((b/'trial_records.json').read_text())}
    out=b/'analysis';out.mkdir(exist_ok=True)
    for n in args.trials:
        r=rows[n];m=ObservedPartMap()
        with np.load(b/f'observations_{n:02d}.npz') as o:
            fx,fy,cx,cy,w,h=o['intrinsic'];intr=SimpleNamespace(fx=fx,fy=fy,cx=cx,cy=cy)
            for d,l,x in zip(o['depths'],o['labels'],o['poses']):m.integrate(d,l,x,intr)
        trace=json.loads((b/f'backend_trace_{n:02d}.json').read_text())[-1]
        poses=np.array([t['pose'] for t in trace['tracks']]).reshape(-1,4,4)
        np.savez_compressed(out/f'part_cloud_{n:02d}.npz',points=m.points,labels=m.labels,
            allowed=r['allowed_parts'],old_poses=poses,table_height=.2)
        print(n,len(m.points),flush=True)


if __name__=='__main__':main()
