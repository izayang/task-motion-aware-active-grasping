"""Register new-layout pairs. Sub-batches are immutable once prepared."""
from collections import Counter
import hashlib
import json
from pathlib import Path
import sys
ROOT=Path(__file__).resolve().parents[3]
HERE=Path(__file__).resolve().parent
RAW=ROOT/'outputs/lazy_random_200_20261128'
sys.path.insert(0,str(ROOT/'benchmarks/occlusion'))
from prepare import check_assets,materialize
def read(p):return json.loads(p.read_text())
def save(path,value):
    tmp=path.with_suffix('.tmp');tmp.write_text(json.dumps(value,ensure_ascii=False,indent=2)+'\n');tmp.replace(path)
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def prepare():
    pairs=read(HERE.parent/'g4_v2/large_geometry_check.json')['accepted']
    suite=read(ROOT/'benchmarks/occlusion/multi400.json')
    source={r['case_id']:r for r in suite['trials']}
    old=read(ROOT/'outputs/g4_v2_20261128/short60_balanced/experiment_plan.json')['trials']
    templates={(r['object_id'],r['part_task']):r for r in old if r['ablation_arm']=='lazy'}
    assert len({r['case_id'] for r in pairs})==len(pairs)==200
    assert len({r['source_case_id'] for r in pairs})==91 and sum(r['direction']!='unconstrained' for r in pairs)==53
    assert Counter(r['first'] for r in pairs)=={'combined':100,'random_nbv':100}
    assets=check_assets();trials=[];stages=[]
    for i,pr in enumerate(pairs):
        r=source[pr['case_id']]
        assert (r['object_id'],r['part_task'],r['source_case_id'])==(pr['object_id'],pr['part'],pr['source_case_id'])
        template=templates[r['object_id'],r['part_task']]
        order=['lazy_g4','random_nbv']
        if pr['first']=='random_nbv':order.reverse()
        for arm in order:
            row=dict(template)
            for k in ('object_id','object_name','family','part_task','part_task_name','allowed_parts','case_id','scene_id','obstacle_count','obstacle_layout','case_origin','source_case_id','target_index'):
                row[k]=r[k]
            row.update(task=pr['direction'],band=pr['source_band'],parent_band=pr['source_band'],rendered=pr['rendered'],
                calibration_occlusion=pr['rendered']['object_occlusion'],calibration_part_occlusion=pr['rendered']['part_occlusion'],
                run_seed=pr['backend_seed'],backend_seed=pr['backend_seed'],ablation_arm=arm,observation_protocol=arm,approach_backup=False,
                check_final_approach=False,cohort='large200',repeat=1,pair_number=i+1,config=r['scene_id']+'.yaml')
            row['global_trial']=len(trials)+1;trials.append(row)
        if i+1 not in [2,50,100,150,200]:continue
        name=f'to_{i+1:03d}';out=RAW/name
        materialize(dict(trials=trials,scenes=suite['scenes'],seed=270295,reference_algorithm_commit=suite['reference_algorithm_commit']),
            assets,out,name,trial_overrides=trials,gui=False)
        stages.append(dict(name=name,n=len(trials),protocol_sha256=sha(out/'protocol.json'),plan_sha256=sha(out/'experiment_plan.json')))
        trials=[]
    save(HERE/'registration.json',dict(stages=stages,geometry_sha256=sha(HERE.parent/'g4_v2/large_geometry_check.json'),
        primary='paired strict task success difference, lazy minus random',bootstrap_seed=271202,bootstrap_replicates=40000,
        directions={'top':27,'side':26,'unconstrained':147},secondary=['clean success','wall time','motion','contact','planning calls'],
        source_clusters=91,process_seed=270295,protocol_sha256=sha(HERE/'protocol.md')))
if __name__=='__main__':prepare()
