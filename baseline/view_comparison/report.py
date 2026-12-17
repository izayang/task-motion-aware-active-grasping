"""Verify the frozen pairing and produce slide figures from independently audited physics."""
import argparse
from collections import Counter
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
RAW = ROOT / 'outputs/view_comparison_20261127/formal'
LABELS = dict(stationary='Fixed wrist', fixed_early='Fixed arc · early stop', fixed_full='Fixed arc · full sweep',
              focused='Contact evidence (G4)', geometry='Occlusion geometry (G2)', region='Part information', gcn='GCNGrasp-VP')
COLORS = dict(stationary='#84949c', fixed_early='#527787', fixed_full='#527787', focused='#00786f',
              geometry='#42618d', region='#7880a0', gcn='#945f29')


def read(path):
    return json.loads(path.read_text())


def export(path, data):
    path.write_text(json.dumps(data, indent=2, ensure_ascii=False, allow_nan=False) + '\n')


def rows_for(stage, schedule):
    run = RAW / stage
    audited = read(run / 'strict_results.json')
    records = read(run / 'trial_records.json')
    assert len(records) == audited['reset_count'] == len(audited['rows'])
    blocks = schedule[stage] if stage != 'external' else schedule['1'] + schedule['2']
    expected = [(b['case'], b['seed'], m, b['arc_sign']) for b in blocks for m in b['methods']]
    if stage == 'external':
        screwdriver = {r['case_id'] for r in read(ROOT/'results/strict_main_20261127/registration.json')['layouts']
                       if r['object_id'] == '043_phillips_screwdriver' and r['part_task'] == 'handle'}
        assert len(screwdriver) == 3
        expected = [(b['case'], b['seed'], 'gcn', b['arc_sign']) for b in blocks if b['case'] in screwdriver]
    assert [(r['case_id'], r['run_seed'], r['ablation_arm'], r['arc_sign']) for r in records] == expected
    result = []
    for r, audit in zip(records, audited['rows']):
        assert (r['global_trial'], r['case_id'], r['ablation_arm']) == (audit['trial'], audit['case_id'], audit['arm'])
        ds = r['path_decisions']
        issued = [d for d in ds if d['chosen'] is not None and 'execution' in d]
        for d in issued:
            assert not d['paths'][d['chosen']]['camera_safety']['blocked']
        if audit['arm'] == 'gcn':
            for d in ds:
                assert len(d['field']['losses']) == len(d['paths'])
                assert d['view_objective']['config']['weight'] == 0
        assert len(ds) <= 8 and audit['view_frames'] <= 80
        fixed = audit['arm'].startswith('fixed_')
        if fixed:
            assert len(ds) <= 3 and [(x['polar'], x['azimuth']) for x in ds] == [
                (polar, (ds[0]['azimuth'] + r['arc_sign']*angle) % 360)
                for polar, angle in [(30,0),(60,45),(60,90)][:len(ds)]]
        if audit['arm'] == 'stationary':
            assert not ds
        cols = ['trial','case_id','arm','physical','part_success','task_success','clean_task_success','view_frames',
                'observation_m','task_s','result','stop_reason','physics_sha256','milestones','angle_deg','force_shares']
        row = {k:audit[k] for k in cols}
        row['initial_q'] = audit['initial_q']
        row['initial_object_poses'] = [o['pose'] for o in audit['initial_objects']]
        row.update(stage=stage, seed=r['run_seed'], band=r['band'], direction=r['task'], part=r['part_task'],
                   object_id=r['object_id'], decisions=len(ds), requests=len(issued), arc_sign=r['arc_sign'])
        if fixed:
            completed = sum(bool(d['execution'].get('success')) for d in issued)
            row.update(waypoints_completed=completed, waypoints_skipped=len(ds)-len(issued),
                       waypoints_interrupted=len(issued)-completed, waypoints_unattempted=3-len(ds))
            row['waypoint_skip_causes'] = [
                'camera_clearance' if d['paths'][0].get('camera_safety',{}).get('blocked')
                else 'no_ik' if d['paths'][0].get('ik_solved') is False else 'no_plan'
                for d in ds if d['chosen'] is None]
        result.append(row)
    return result


def stats(rows):
    metrics = dict(n=len(rows), **{k:sum(r[k] for r in rows) for k in ['physical','part_success','task_success','clean_task_success']},
                **{k:float(np.mean([r[k] for r in rows])) for k in ['observation_m','task_s','requests','view_frames']},
                frames_at_cap=sum(r['view_frames']==80 for r in rows), stops=dict(Counter(r['result'] for r in rows)))
    if rows[0]['arm'].startswith('fixed_'):
        metrics['waypoints'] = {k:sum(r['waypoints_'+k] for r in rows) for k in
                                ('completed','skipped','interrupted','unattempted')}
        metrics['waypoint_skip_causes'] = dict(Counter(c for r in rows for c in r['waypoint_skip_causes']))
    return metrics


def paired(rows, left, right):
    a={(r['case_id'],r['seed']):r for r in rows if r['arm']==left}
    b={(r['case_id'],r['seed']):r for r in rows if r['arm']==right}
    assert a.keys()==b.keys()
    cases=sorted({case for case,seed in a})
    rng=np.random.default_rng(20261127)
    resample=rng.integers(len(cases),size=(40000,len(cases)))
    wins=sum(a[k]['task_success'] and not b[k]['task_success'] for k in a)
    losses=sum(b[k]['task_success'] and not a[k]['task_success'] for k in a)
    out=dict(n=len(a),layouts=len(cases),wins=wins,losses=losses,ties=len(a)-wins-losses)
    for key in ['task_success','observation_m','requests','task_s']:
        delta=np.array([np.mean([a[k][key]-b[k][key] for k in a if k[0]==c]) for c in cases])
        info=dict(difference=float(delta.mean()))
        if len(cases)>=10:
            info['layout_bootstrap_ci95']=np.quantile(delta[resample].mean(axis=1),[.025,.975]).tolist()
        out[key]=info
    return out


def plot(arms, title, note, dest):
    plt.rcParams.update({'font.family':['DejaVu Sans'],'axes.unicode_minus':False})
    fig,(a,b)=plt.subplots(1,2,figsize=(11,5),sharey=True,gridspec_kw={'wspace':.22})
    y=np.arange(len(arms))
    names=list(arms)
    colors=[COLORS[n] for n in names]
    for ax,k,label in [(a,'task_success','Task success (%)'),(b,'observation_m','Mean camera travel (cm)')]:
        values=[100*arms[n][k]/arms[n]['n'] if k=='task_success' else 100*arms[n][k] for n in names]
        ax.barh(y,values,color=colors,height=.57)
        ax.set_xlim(0,125 if k=='task_success' else max(max(values)*1.25,1))
        ax.set_xlabel(label)
        ax.grid(axis='x',color='#dce1e1',lw=.7)
        ax.set_axisbelow(True)
        ax.spines[['left','top','right']].set_visible(False)
        ax.tick_params(axis='y',length=0)
        for i,(n,v) in enumerate(zip(names,values)):
            text=f"{v:.0f}% ({arms[n][k]}/{arms[n]['n']})" if k=='task_success' else f'{v:.1f}'
            ax.text(v+1.3 if k=='task_success' else v+max(values)*.018,i,text,va='center',fontsize=10)
    a.set(yticks=y,yticklabels=[LABELS[n] for n in names],xticks=[0,25,50,75,100])
    a.invert_yaxis()
    fig.subplots_adjust(left=.22,right=.97,bottom=.21,top=.81)
    fig.text(.04,.90,title,fontsize=18,weight='bold')
    fig.text(.04,.075,note,fontsize=9,color='#41505a')
    if 'gcn' in arms:
        fig.text(.04,.032,'GCN reached the handle in all six trials. One approach measured 30.000169° and exceeded the 30° limit.',
                 fontsize=9,color='#41505a')
    fig.savefig(dest,dpi=220)
    plt.close(fig)


def plot_differences(summary, dest):
    comparisons = [
        ('focused-stationary', 'G4 − Initial pose'), ('fixed_early-fixed_full', 'Early stop − Full sweep'),
        ('focused-fixed_early', 'G4 − Fixed, early stop'), ('focused-geometry', 'G4 − Occlusion geometry'),
        ('focused-region', 'G4 − Target region')]
    measures = [('task_success', 'Task success difference (pp)'), ('observation_m', 'Camera travel difference (cm)')]
    fig, axes = plt.subplots(1, 2, figsize=(11, 5), sharey=True)
    fig.subplots_adjust(left=.23, right=.96, bottom=.23, top=.80, wspace=.20)
    for ax, (metric, label) in zip(axes, measures):
        ax.axvline(0, color='#81909a', ls='--', lw=1)
        for i, (key, name) in enumerate(comparisons):
            result = summary['pairs'][key][metric]
            point = 100 * result['difference']
            lo, hi = np.multiply(100, result['layout_bootstrap_ci95'])
            ax.hlines(i, lo, hi, color='#337687', lw=2)
            ax.plot(point, i, 'o', color='#0a645f', ms=7)
        ax.set_xlabel(label)
        ax.grid(axis='x', color='#e3e6e7', lw=.6)
        ax.set_axisbelow(True)
        ax.tick_params(axis='y', length=0)
        ax.spines[['top', 'right', 'left']].set_visible(False)
        ax.margins(x=.09, y=.13)
    axes[0].set(yticks=range(len(comparisons)), yticklabels=[n for _, n in comparisons])
    axes[0].invert_yaxis()
    fig.text(.05, .90, 'Paired changes in success and wrist travel', fontsize=18, weight='bold')
    fig.text(.05, .095, 'Dots show paired means (left minus right). Lines show 95% intervals from resampling layouts.', fontsize=10)
    fig.text(.05, .045, 'Positive success differences favor the left policy. Negative travel differences indicate shorter paths. All failures count.', fontsize=10)
    fig.savefig(dest, dpi=220)
    plt.close(fig)


def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('stage',choices=['1','2','external'])
    stage=parser.parse_args().stage
    schedule=read(ROOT/'baseline/observation_schedule.json')['batches']
    if stage=='external':
        gcn=rows_for(stage,schedule)
        keys={(r['case_id'],r['seed']) for r in gcn}
        rows=[r for r in read(HERE/'final_trials.json') if (r['case_id'],r['seed']) in keys and r['arm'] in ('focused','geometry')]+gcn
        names=['gcn','focused','geometry']
        contrasts=[('focused','gcn'),('geometry','gcn')]
        title='Screwdriver handle · Shared grasp backend'
        note='3 selected layouts × 2 seeds. GCN uses class, verb and visible points. G4 uses visible part labels.'
        tag='external'
    else:
        rows=rows_for('1',schedule)
        if stage=='2':
            rows+=rows_for('2',schedule)
        names=list(LABELS)[:-1]
        contrasts=[('focused','stationary'),('fixed_early','fixed_full'),('focused','fixed_early'),
                   ('focused','geometry'),('focused','region'),('focused','fixed_full')]
        title='Wrist camera policies under occlusion'
        tag='batch1' if stage=='1' else 'final'
        note=f'30 layouts × {stage} seed(s). Travel includes failures. Up to three arc waypoints and a shared frame budget.'
    arms={name:stats([r for r in rows if r['arm']==name]) for name in names}
    resets = {}
    max_joint = max_object = max_angle = 0.
    for row in rows:
        key = row['case_id'], row['seed']
        ref = resets.setdefault(key, row)
        max_joint = max(max_joint, float(np.max(np.abs(np.subtract(ref['initial_q'], row['initial_q'])))))
        assert len(ref['initial_object_poses']) == len(row['initial_object_poses'])
        for (a, qa), (b, qb) in zip(ref['initial_object_poses'], row['initial_object_poses']):
            max_object = max(max_object, float(np.linalg.norm(np.subtract(a, b))))
            cosine = abs(np.dot(qa, qb)) / (np.linalg.norm(qa) * np.linalg.norm(qb))
            max_angle = max(max_angle, float(np.degrees(2*np.arccos(np.clip(cosine, 0, 1)))))
    summary=dict(reset_deviation_from_first_arm=dict(max_joint_rad=max_joint, max_object_m=max_object,
                 max_object_deg=max_angle), arms=arms,pairs={a+'-'+b:paired(rows,a,b) for a,b in contrasts})
    export(HERE/(tag+'_trials.json'),rows)
    export(HERE/(tag+'_summary.json'),summary)
    plot(arms,title,note,HERE/(tag+'.png'))
    if stage == '2':
        plot_differences(summary, HERE/'paired_differences.png')


if __name__=='__main__':
    main()
