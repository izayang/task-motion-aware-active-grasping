"""Reconstruct the historical anchor flips and the safety evidence for the Q&A slide."""
from collections import Counter
from statistics import median
import numpy as np
from audit import HERE, ROOT, PREVIOUS, below_table, read, save


def main():
    old=read(ROOT/'results/strict_main_20261127/final_trials.json')
    new=read(HERE.parent/'final_trials.json')
    summary={}
    for old_arm,new_arm in [('G4','focused'),('G2','geometry')]:
        past={(r['case_id'],r['seed']):r for r in old if r['arm']==old_arm}
        pairs=[(past[r['case_id'],r['seed']],r) for r in new if r['arm']==new_arm]
        joint=max(np.abs(np.subtract(a['initial_q'],b['initial_q'])).max() for a,b in pairs)
        mm=1000*max(np.linalg.norm(np.subtract(x['pose'][0],y[0])) for a,b in pairs
                    for x,y in zip(a['initial_objects'],b['initial_object_poses']))
        summary[old_arm]=dict(n=len(pairs),original=sum(a['task_success'] for a,b in pairs),
                              repeat=sum(b['task_success'] for a,b in pairs),max_joint_rad=joint,max_position_mm=mm,
                              both_success=sum(a['task_success'] and b['task_success'] for a,b in pairs),
                              both_fail=sum(not a['task_success'] and not b['task_success'] for a,b in pairs),
                              new_only=sum(not a['task_success'] and b['task_success'] for a,b in pairs),
                              old_only=sum(a['task_success'] and not b['task_success'] for a,b in pairs),
                              old_failures_resolved=dict(Counter(a['result'] for a,b in pairs if not a['task_success'] and b['task_success'])))
    selected=[]
    for stage in ['1','2']:
        run=PREVIOUS/stage
        for r in read(run/'strict_results.json')['rows']:
            if r['arm']=='focused' and r['task_success'] and not r['clean_task_success']:
                selected.append(dict(case=r['case_id'],stage=stage,trial=r['trial'],
                                     objects=list(r['peak_normal_force_N']),peak=max(r['peak_normal_force_N'].values()),
                                     mm=1000*max(r['max_screen_translation_m']),drop=below_table(run,r,.2)))
    summary['nonclean_correct']=dict(n=len(selected),objects=dict(Counter(x for r in selected for x in r['objects'])),
                              median_peak_N=median(r['peak'] for r in selected),median_mm=median(r['mm'] for r in selected),
                              falls=[r for r in selected if r['drop']])
    save(HERE/'previous_audit.json',summary)


if __name__=='__main__':
    main()
