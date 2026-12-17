"""Export the pilot and the two outcome definitions reconstructible for the published runs."""
import argparse
from collections import Counter, deque
import hashlib
import itertools
import json
from pathlib import Path
import statistics
import subprocess
import zipfile

import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[2]
PUBLIC = ROOT/'results/github_views_new_backend400_20261126'


def load(path):
    return json.loads(path.read_text())


def write(path, obj):
    path.write_text(json.dumps(obj, indent=2, ensure_ascii=False)+'\n')


def compare(a,b):
    ids=sorted(a)
    assert set(ids)==set(b)
    x=np.array([int(a[k])-int(b[k]) for k in ids])
    return dict(n=len(ids), first_only=int(sum(x==1)), second_only=int(sum(x==-1)),
                both=sum(bool(a[k] and b[k]) for k in ids),
                neither=sum(not a[k] and not b[k] for k in ids),difference=float(x.mean()))


def public_stats():
    summary=load(PUBLIC/'summary.json')
    cases=load(PUBLIC/'cases.json')
    outputs, picks, clear={}, {}, {}
    for method, rows in cases.items():
        assert len(rows)==len({r['case_id'] for r in rows})==400
        s=summary[method]
        contacts=set().union(*(stage['case_ids'] for stage in s['stage_contacts'].values()))
        picks[method]={r['case_id']:r['physical_success'] for r in rows}
        clear[method]={k:bool(v and k not in contacts) for k,v in picks[method].items()}
        assert sum(picks[method].values())==s['pickups']
        assert sum(clear[method].values())==s['obstacle_contact_and_pickup']['no_contact_success']
        outputs[method]=dict(trials=len(rows),pickups=s['pickups'],
            pickups_without_obstacle_contact=sum(clear[method].values()),part_success=None)
    pairs={}
    for name, data in [('pickups',picks),('pickups_without_obstacle_contact',clear)]:
        paired=compare(data['focused'],data['geometry'])
        # Multinomial resampling is equivalent to sampling the 400 scene IDs with replacement.
        p=np.array([paired['first_only'],paired['second_only'],paired['both']+paired['neither']])/400
        draws=np.random.default_rng(20261127).multinomial(400,p,100000)
        paired['paired_bootstrap95']=np.quantile((draws[:,0]-draws[:,1])/400.,[.025,.975]).tolist()
        pairs[name]=paired
    return dict(methods=outputs,focused_minus_geometry=pairs,
                cases_sha256=hashlib.sha256((PUBLIC/'cases.json').read_bytes()).hexdigest(),
                reason_for_missing_part_outcome='Published per-case data omit target-face and per-finger force histories.')


def export_windows(run, dest, rows, protocol):
    """Keep the exact last half second of every trial alongside the compact results."""
    records=load(run/'trial_records.json')
    trials=[]
    annotation_hashes={}
    with zipfile.ZipFile(dest/'terminal_windows.zip','w',zipfile.ZIP_DEFLATED) as archive:
        for row,record in zip(rows,records):
            assert row['trial']==record['global_trial']
            file=row['physics_file']
            with (run/file).open('rb') as stream:
                window=deque(stream,maxlen=30)
            assert len(window)==30
            archive.writestr(file,b''.join(window))
            oid=record['object_id']
            for ext in ('.json','.npz'):
                name=oid+ext
                annotation_hashes['data/contact_regions/annotations/'+name]=protocol[
                    'source_sha256']['benchmarks/occlusion/annotations/'+name]
            trials.append(dict(file=file,trial=row['trial'],object_id=oid,allowed_parts=record['allowed_parts'],
                               initial_z_m=record['audit']['target_initial_z_m'],physical_success=row['physical'],
                               **{k:row[k] for k in ('direction','angle_deg','first_bilateral_joints',
                                                     'part_success','task_success','force_shares')}))
        archive.writestr('index.json',json.dumps(dict(trials=trials,annotation_hashes=annotation_hashes,
                          evaluation_protocol=load(run/'evaluation_protocol.json'))))


def plot_outcomes(rows, dest):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.colors import ListedColormap
    from matplotlib.font_manager import fontManager

    font=Path('/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf')
    if font.exists():
        fontManager.addfont(font)
        plt.rcParams['font.family']='DejaVu Sans'
    arms={'original':'Upstream ActiveGrasp','geometry_0':'Geometry · λ=0','geometry_025':'Geometry · λ=0.25',
          'focused_0':'Focused · λ=0','focused_025':'Focused · λ=0.25',
          'final_approach':'Focused + final check','reasoned_recovery':'Focused + reason-based retries'}
    cases=sorted({(r['case_id'],r['part']) for r in rows})
    outcomes={(r['arm'],r['case_id']):int(r['physical'])+int(r['task_success'])+int(r['clean_task_success'])
              for r in rows}
    matrix=np.array([[outcomes[arm,case] for case,_ in cases] for arm in arms])
    fig,ax=plt.subplots(figsize=(11.8,4.8))
    ax.imshow(matrix,cmap=ListedColormap(['#edf0f1','#cf9478','#518383','#164248']),
              vmin=-.5,vmax=3.5,aspect='auto',interpolation='nearest')
    for i,j in np.ndindex(matrix.shape):
        value=matrix[i,j]
        ax.text(j,i,['No stable lift','Wrong part','Extra contact','Pass'][value],ha='center',va='center',
                fontsize=10,color='white' if value>=2 else '#253338')
    ax.set_yticks(range(len(arms)),arms.values())
    ax.set_xticks(range(len(cases)),[('Mug handle' if part=='handle' else 'Spoon bowl')+' '+str(case) for case,part in cases])
    ax.tick_params(length=0,labelsize=10,pad=6)
    for edge in ax.spines.values():edge.set_visible(False)
    ax.set_xticks(np.arange(.5,len(cases)-.5),minor=True)
    ax.set_yticks(np.arange(.5,len(arms)-.5),minor=True)
    ax.grid(which='minor',color='white',linewidth=2)
    ax.tick_params(which='minor',length=0)
    fig.suptitle('Seven policies on six layouts',x=.02,ha='left',fontsize=16)
    fig.text(.02,.03,'Both Pass and Extra contact require a compliant grasp. Extra contact includes the scene or a non-finger link on the target.',fontsize=9)
    fig.subplots_adjust(left=.26,right=.985,top=.86,bottom=.17)
    fig.savefig(dest/'paired_outcomes.png',dpi=150,facecolor='white')
    plt.close(fig)


def validate_snapshot(run, protocol):
    with zipfile.ZipFile(run/'registered_source.zip') as archive:
        for name,digest in protocol['source_sha256'].items():
            assert hashlib.sha256(archive.read(name)).hexdigest()==digest, name
    assert not list(run.glob('infrastructure_failure_*.json'))


def write_trials(dest, rows):
    write(dest/'trials.json',[{k:v for k,v in r.items() if k not in (
        'initial_q','initial_objects','first_bilateral_joints')} for r in rows])


def reset_errors(rows):
    distances,angles,joints=[],[],[]
    for layout in sorted({r['scene'] for r in rows}):
        for a,b in itertools.combinations([r for r in rows if r['scene']==layout],2):
            joints.append(np.max(np.abs(np.subtract(a['initial_q'],b['initial_q']))))
            assert len(a['initial_objects'])==len(b['initial_objects'])
            for pa,pb in zip(a['initial_objects'],b['initial_objects']):
                assert pa['name']==pb['name']
                distances.append(np.linalg.norm(np.subtract(pa['pose'][0],pb['pose'][0])))
                angles.append(np.degrees((Rotation.from_quat(pa['pose'][1]).inv()*Rotation.from_quat(pb['pose'][1])).magnitude()))
    return dict(object_m=max(distances),object_deg=max(angles),joint_rad=max(joints))


def summarize_diagnostic(run,dest):
    rows=load(run/'audited_trials.json')
    assert len(rows)==6 and {r['cohort'] for r in rows}=={'diagnostic'}
    paired={}
    for case in sorted({r['case_id'] for r in rows}):
        arms={r['arm']:r for r in rows if r['case_id']==case}
        assert set(arms)=={'focused_025','reasoned_recovery'} and len(arms)==2
        paired[case]={arm:dict(trial=r['trial'],result=r['result'],physical=r['physical'],
                       task_success=r['task_success'],clean_task_success=r['clean_task_success'],
                       validation=r['validation_outcomes'],recovery=[e['recovery_decision'] for e in r['recovery']])
                      for arm,r in arms.items()}
    assert len(paired)==3
    dest.mkdir(parents=True,exist_ok=True)
    plan=load(run/'experiment_plan.json')
    protocol=load(run/'protocol.json')
    validate_snapshot(run,protocol)
    write(dest/'summary.json',dict(cases=paired,plan_sha256=protocol['plan_sha256'],design=plan['design'],
          public_cases_sha256=plan['source_results_sha256'],source_entries_verified=len(protocol['source_sha256']),
          max_pairwise_reset_error=reset_errors(rows)))
    write_trials(dest,rows)
    export_windows(run,dest,rows,protocol)


def summarize(run, dest):
    rows=load(run/'audited_trials.json')
    plan=load(run/'experiment_plan.json')
    assert len(rows)==len(plan['trials'])==52
    dest.mkdir(parents=True,exist_ok=True)
    counts=Counter(r['cohort'] for r in rows)
    assert counts=={'paired':42,'repeat':4,'instruction':6}
    paired=[r for r in rows if r['cohort']=='paired']
    arms={}
    for arm in sorted({r['arm'] for r in paired}):
        sub=[r for r in paired if r['arm']==arm]
        assert len({r['case_id'] for r in sub})==len(sub)==6
        arms[arm]=dict(n=len(sub),**{k:sum(r[k] for r in sub)
            for k in ('physical','part_success','task_success','clean_task_success','final_checks','final_checks_blocked',
                      'approach_rechecks','approach_rechecks_blocked')},
            obstacle_contact=sum(any('occluder' in kinds for kinds in r['phase_contact_frames'].values()) for r in sub),
            mean_task_s=statistics.mean(r['task_s'] for r in sub),
            mean_observation_m=statistics.mean(r['observation_m'] for r in sub),
            mean_joint_rad=statistics.mean(r['total_joint_rad'] for r in sub),
            views_mean=statistics.mean(r['view_frames'] for r in sub),
            recovery_decisions=dict(Counter(e['recovery_decision'] for r in sub for e in r['recovery'])))
    contrasts={}
    for a,b in [('focused_025','geometry_025'),('focused_0','geometry_0'),
                ('focused_025','focused_0'),('geometry_025','geometry_0'),
                ('focused_025','original'),('reasoned_recovery','focused_025'),('final_approach','focused_025')]:
        contrasts[a+'__'+b]={}
        for k in ('physical','task_success','clean_task_success'):
            aa={r['case_id']:r[k] for r in paired if r['arm']==a}
            bb={r['case_id']:r[k] for r in paired if r['arm']==b}
            contrasts[a+'__'+b][k]=compare(aa,bb)
    plan_hash=hashlib.sha256((run/'experiment_plan.json').read_bytes()).hexdigest()
    counts=dict(total=len(rows),cohorts=counts,paired_arms=arms,contrasts=contrasts,
                max_pairwise_reset_error=reset_errors(rows),
                plan_sha256=plan_hash,evaluation_protocol=load(run/'evaluation_protocol.json')['metric_id'],
                project_base_commit=plan['algorithm_commit'],seed=plan['seed'])
    repeats=[]
    for repeat in (r for r in rows if r['cohort']=='repeat'):
        first=next(r for r in paired if (r['case_id'],r['arm'])==(repeat['case_id'],repeat['arm']))
        repeats.append(dict(case=first['case_id'],arm=first['arm'],paired_trial=first['trial'],
                            repeat_trial=repeat['trial'],same_physical=first['physical']==repeat['physical'],
                            same_task=first['task_success']==repeat['task_success'],
                            task_s_difference=repeat['task_s']-first['task_s']))
    counts['repeats']=repeats
    protocol=load(run/'protocol.json')
    validate_snapshot(run,protocol)
    counts['validation']=dict(source_entries_verified=len(protocol['source_sha256']),
                              upstream_activegrasp_commit=subprocess.check_output(
                                  ['git','-C',str(ROOT/'baseline/active_grasp'),'rev-parse','HEAD'],text=True).strip(),
                              raw_physics_rate_hz=60,completed_trials=len(rows),
                              physics_frames=sum(r['physics_frames'] for r in load(run/'state_recordings.json')),
                              compute=load(run/'compute.json'))
    counts['layout_visibility']=load(run/'layout_visibility.json')
    assert len(counts['layout_visibility'])==6
    write(dest/'summary.json',counts)
    write_trials(dest,rows)
    write(dest/'published_400.json',public_stats())
    export_windows(run,dest,rows,protocol)
    plot_outcomes(paired,dest)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run',type=Path)
    parser.add_argument('output',type=Path)
    parser.add_argument('--diagnostic',action='store_true')
    args=parser.parse_args()
    if args.diagnostic:summarize_diagnostic(args.run,args.output)
    else:summarize(args.run,args.output)
