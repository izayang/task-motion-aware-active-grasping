"""Check registration, preflight evidence, and freeze the analysis implementation."""
import hashlib
import json
from collections import Counter
from pathlib import Path

ROOT=Path(__file__).resolve().parents[2]
DATA=ROOT/'outputs/strict_main_20261127'
DEST=ROOT/'results/strict_main_20261127'
def load(path):return json.loads(path.read_text())
def digest(path):return hashlib.sha256(path.read_bytes()).hexdigest()

def main():
    registration=DEST/'registration.json'
    assert digest(registration)==(DEST/'registration.sha256').read_text().split()[0]
    m=load(registration);assert len(m['layouts'])==30
    assert len({(r['object_id'],r['part_task'],r['band']) for r in m['layouts']})==30
    assert Counter(r['task'] for r in m['layouts'])=={'top':4,'side':4,'unconstrained':22}
    assert not set(m['excluded_case_ids']).intersection(r['case_id'] for r in m['layouts'])
    for r in m['layouts']:
        bins={'light':(.2,.4),'moderate':(.4,.6),'heavy':(.6,.8)}
        l,h=bins[r['band']];v=r['rendered'];assert l<=v['object_occlusion']<h
        assert 0<=v['part_visible']<=v['part_reference'] and v['part_reference']>0
    pre=DATA/'preflight'
    result=load(pre/'strict_results.json')
    assert result['snapshots'] and result['reset_count']==len(result['rows'])>=5
    assert all(x['initial_camera_error_m']<1e-5 for x in result['snapshots'])
    assert any(r['force_shares'] is not None for r in result['rows'])
    assert any(r['peak_normal_force_N'] for r in result['rows'])
    assert all('max_screen_translation_m' in r for r in result['rows'])
    sources=load(pre/'protocol.json')['source_sha256']
    plans={}
    for stage in (1,2):
        run=DATA/f'batch{stage}';p=load(run/'protocol.json')
        plans[str(stage)]=p['plan_sha256']
        assert digest(run/'experiment_plan.json')==p['plan_sha256']
        assert all(p['source_sha256'][k]==v for k,v in sources.items() if not k.startswith('outputs/'))
        rows=load(run/'experiment_plan.json')['trials']
        assert [[r['case_id'],r['ablation_arm'],r['run_seed']] for r in rows]==m['schedule'][str(stage)]
        assert len(rows)==150
        for r in rows:
            method,info,weight=m['arms'][r['ablation_arm']]
            assert (r['method'],r['information'],r['motion_objective']['weight'])==(method,info,weight)
            assert r['check_final_approach']==(r['ablation_arm']=='G5')
            assert r['run_seed']==m['seed_offsets'][stage-1]+r['case_id']
    files=['audit_proposal_pilot.py','strict_metrics.py','report_strict_main.py','replay_strict_rejection.py',
           'release_strict_main.py','run_strict_batches.sh']
    gate=dict(registration_sha256=digest(registration),plans=plans,reset_checks=result['reset_count'],
              rejection_replays=result['snapshots'],preflight_results_sha256=digest(pre/'strict_results.json'),
              analysis_sha256={f:digest(ROOT/'tools/reporting'/f) for f in files},
              all_five_groups=True,physical_force_mapping=True)
    for path in (DATA/'preflight_release.json',DEST/'preflight_release.json'):
        path.write_text(json.dumps(gate,indent=2)+'\n')
    print('Released both registered batches')
if __name__=='__main__':main()
