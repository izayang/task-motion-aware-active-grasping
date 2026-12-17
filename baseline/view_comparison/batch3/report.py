"""Aggregate the frozen Batch 3 comparison and its separately matched Batch 2 anchor."""
import argparse
from collections import Counter
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

from audit import HERE, ROOT, read, save

ARMS=('random_nbv','focused')
TITLES={'random_nbv':'Random NBV','focused':'G4'}
METRICS=('task_success','clean_task_success','observation_m','task_s','requests','view_frames',
         'peak_N','max_screen_mm','fell_below_table')


def quantiles(values):
    if not len(values):
        return None
    a=np.asarray(values,dtype=float)
    return dict(mean=float(a.mean()),median=float(np.median(a)),p90=float(np.quantile(a,.9)),max=float(a.max()))


def summarize(rows):
    counts={key:sum(bool(r[key]) for r in rows) for key in ('physical','part_success','task_success','clean_task_success',
                                                            'fell_below_table')}
    summary=dict(n=len(rows),**counts)
    for key in METRICS[2:-1]:
        summary[key]=quantiles([r[key] for r in rows])
    summary['frames_at_cap']=sum(r['view_frames']==80 for r in rows)
    summary['stops']=dict(Counter(r['result'] for r in rows))
    summary['drop_cases']=[[r['case_id'],r['seed'],r['drop_proxy']] for r in rows if r['drop_proxy']]
    steps=[step for r in rows for step in r['steps']]
    summary['summed_logged_decisions']={k:sum(s[k] for s in steps) for k in steps[0]} if steps else {}
    for name,subset in [('with_contact',[r for r in rows if r['peak_N']>0]),
                        ('successful_with_contact',[r for r in rows if r['task_success'] and r['peak_N']>0])]:
        summary[name]=dict(n=len(subset),peak_N=quantiles([r['peak_N'] for r in subset]),
                           max_screen_mm=quantiles([r['max_screen_mm'] for r in subset]),
                           contact_trials={kind:sum(kind in r['peak_normal_force_N'] for r in subset)
                                           for kind in ('occluder','table','nonfinger_target')})
    return summary


def contrast(pairs, fields):
    grouped={}
    for g,r in pairs:
        grouped.setdefault(g['case_id'],[]).append((g,r))
    if not grouped:
        return dict(n=0,layouts=0)
    groups=list(grouped.values())
    rng=np.random.default_rng(20261128)
    sampled=rng.integers(len(groups),size=(40000,len(groups)))
    sizes=np.asarray([len(group) for group in groups])
    result=dict(n=len(pairs),layouts=len(groups))
    for k in fields:
        sums=np.array([sum(float(g[k])-float(r[k]) for g,r in group) for group in groups])
        draws=sums[sampled].sum(axis=1)/sizes[sampled].sum(axis=1)
        result[k]=dict(delta=float(sums.sum()/sizes.sum()),ci95=np.quantile(draws,[.025,.975]).tolist(),
                       layout_positive=int((sums>0).sum()),layout_zero=int((sums==0).sum()),
                       layout_negative=int((sums<0).sum()))
    return result


def match_outcomes(pairs):
    return {name:sum((g['task_success'],r['task_success'])==state for g,r in pairs)
            for state,name in [((True,True),'both_success'),((False,False),'both_fail'),
                               ((True,False),'first_only'),((False,True),'second_only')]}


def chart(summary, dest):
    arms=summary['arms']
    metrics=[('task_success','Task success rate','%',100),('clean_task_success','Clean success rate','%',100),
             ('observation_m','Mean camera travel','cm',100),('task_s','Mean total time','s',1)]
    plt.rcParams.update({'font.family':['DejaVu Sans'],'axes.unicode_minus':False})
    fig, axes=plt.subplots(2,2,figsize=(11,6.6))
    fig.subplots_adjust(left=.12,right=.95,top=.80,bottom=.18,wspace=.30,hspace=.92)
    for ax,(k,name,unit,factor) in zip(axes.flat,metrics):
        delta=summary['paired'][k];lo,hi=np.asarray(delta['ci95'])*factor
        binary=k.endswith('success')
        values=[arms[a][k]/arms[a]['n']*100 if binary else arms[a][k]['mean']*factor for a in ARMS]
        ax.barh([1,0],values,color=['#688299','#087866'],height=.54)
        ax.set_yticks([1,0],[TITLES[a] for a in ARMS],fontsize=10)
        ax.set_title(name+' ('+unit+')',loc='left',fontsize=13,weight='bold')
        ax.set_xlim(0,125 if binary else max(values)*1.35)
        if binary:
            ax.set_xticks([0,25,50,75,100])
        ax.spines[['top','left','right']].set_visible(False)
        ax.tick_params(axis='y',length=0);ax.grid(axis='x',alpha=.15);ax.set_axisbelow(True)
        for i,(arm,val) in enumerate(zip(ARMS,values)):
            label=f"{val:.1f}  ({arms[arm][k]}/{arms[arm]['n']})" if binary else f'{val:.1f}'
            ax.text(val+max(values)*.025,1-i,label,va='center',fontsize=10)
        ax.text(0,-.34,f"G4 minus random  {factor*delta['delta']:+.1f}  [{lo:+.1f}, {hi:+.1f}] "+('pp' if binary else unit),
                transform=ax.transAxes,color='#414b51',fontsize=9)
    fig.text(.05,.93,'Random views and G4 under the same budget',fontsize=21,weight='bold')
    fig.text(.05,.86,f"Per method {arms['focused']['n']} trials paired by layout and generator seed",fontsize=12)
    fig.text(.05,.03,'All attempts included. Brackets give 95% intervals from resampling layouts.',fontsize=10)
    fig.savefig(dest,dpi=200);plt.close(fig)


def main():
    parser=argparse.ArgumentParser();parser.add_argument('stage',choices=['1','2'])
    stage=parser.parse_args().stage
    rows=read(HERE/'1_trials.json')
    if stage=='2':
        rows+=read(HERE/'2_trials.json')
        order1={r['case_id']:r['arm'] for r in rows[:60:2]}
        assert all(order1[r['case_id']]!=r['arm'] for r in rows[60::2])
    for r in rows:
        r['fell_below_table']=bool(r['drop_proxy'])
    keys=lambda r:(r['case_id'],r['seed'])
    maps={a:{keys(r):r for r in rows if r['arm']==a} for a in ARMS}
    assert len(rows)==2*len(maps['focused']) and maps['focused'].keys()==maps['random_nbv'].keys()
    pairs=[(g,maps['random_nbv'][k]) for k,g in maps['focused'].items()]
    both=[(g,r) for g,r in pairs if g['task_success'] and r['task_success']]
    ref={keys(r):r for r in read(HERE.parent/'final_trials.json') if r['arm']=='focused'}
    anchored=[(g,ref[keys(g)]) for g,_ in pairs]
    result=dict(arms={a:summarize(list(maps[a].values())) for a in ARMS},
                paired=contrast(pairs,METRICS),outcomes=match_outcomes(pairs),
                both_success_cost=dict(contrast=contrast(both,('observation_m','task_s')),
                    by_method={a:{k:quantiles([pair[i][k] for pair in both]) for k in ('observation_m','task_s')}
                               for i,a in enumerate(('focused','random_nbv'))}),
                anchor=dict(batch3=sum(g['task_success'] for g,h in anchored),
                            batch2=sum(h['task_success'] for g,h in anchored), **match_outcomes(anchored)))
    result['reset_max_joint_rad']=max(float(np.abs(np.subtract(g['initial_q'],r['initial_q'])).max()) for g,r in pairs)
    result['reset_max_position_mm']=1000*max(np.linalg.norm(np.subtract(x['pose'][0],y['pose'][0]))
        for g,r in pairs for x,y in zip(g['initial_objects'],r['initial_objects']))
    tag='final' if stage=='2' else 'batch3a'
    save(HERE/(tag+'_summary.json'),result)
    chart(result,HERE/(tag+'.png'))


if __name__=='__main__':
    main()
