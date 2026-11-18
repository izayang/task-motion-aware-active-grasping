"""Verify accelerated contact checks on archived, actually observed inputs."""
import argparse,json,time
from pathlib import Path
from types import SimpleNamespace
import numpy as np
from active_grasp.part_task import ObservedPartMap
from active_grasp.graspgen_geometry import contact_evidence
from active_grasp.fast_contact import fast_contact_evidence,fast_finger_veto,warmup_fast_contact
from active_grasp.finger_contact_geometry import FingerContactGeometry


def main():
    ap=argparse.ArgumentParser();ap.add_argument('run',type=Path);ap.add_argument('--output',type=Path,required=True)
    args=ap.parse_args();warmup_fast_contact();finger=FingerContactGeometry();results=[]
    rows=json.loads((args.run/'analysis/records.json').read_text())
    for trial in (3,8,11,21):
        row=next(r for r in rows if r['global_trial']==trial)
        data=np.load(args.run/f'observations_{trial:02d}.npz')
        trace=json.loads((args.run/f'backend_trace_{trial:02d}.json').read_text())
        # Use a late recorded cloud and all actual fixed candidates retained then.
        event=next(x for x in reversed(trace) if x['tracks']);frame=event['frame']
        memory=ObservedPartMap();intr=SimpleNamespace(**dict(zip(('fx','fy','cx','cy','width','height'),data['intrinsic'])))
        for i in range(frame):memory.integrate(data['depths'][i],data['labels'][i],data['poses'][i],intr)
        poses=np.array([t['pose'] for t in event['tracks']]);timings={};outputs=[]
        for mode in ('reference','compiled'):
            times=[]
            for repeat in range(5):
                start=time.perf_counter()
                ev=(contact_evidence if mode=='reference' else fast_contact_evidence)(
                    memory.points,memory.labels,poses,row['allowed_parts'])
                if mode=='reference':finger.veto_known_forbidden(memory.points,memory.labels,poses,ev,row['allowed_parts'])
                else:fast_finger_veto(finger,memory.points,memory.labels,poses,ev,row['allowed_parts'])
                times.append(time.perf_counter()-start)
            timings[mode]=float(np.median(times));outputs.append(ev)
        for a,b in zip(*outputs):
            assert a['compatible']==b['compatible'] and a['labels']==b['labels']
            assert a.get('finger_mesh_forbidden')==b.get('finger_mesh_forbidden')
            np.testing.assert_allclose(a['points'],b['points'],atol=1e-12)
            assert abs(a['width']-b['width'])<1e-12
        results.append(dict(trial=trial,frame=frame,observed_points=len(memory.points),
            candidate_count=len(poses),median_seconds=timings,
            speedup=timings['reference']/timings['compiled'],all_checks_agree=True))
    args.output.parent.mkdir(parents=True,exist_ok=True)
    args.output.write_text(json.dumps(dict(scope='Frozen observed-input contact microbenchmark, not end-to-end speedup',
        warmup_excluded=True,cases=results),indent=2)+'\n')
    print(json.dumps(results,indent=2))


if __name__=='__main__':main()
