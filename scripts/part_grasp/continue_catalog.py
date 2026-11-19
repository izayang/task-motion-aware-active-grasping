"""Continue the registered schedule without rerunning or hiding failed attempts.

Fresh ROS processes per block avoid losing the remaining schedule to one
uncaught action error. Algorithm code and registered scene files are unchanged.
"""
import hashlib
import json
import os
import shutil
import signal
import subprocess
import time
from pathlib import Path

ROOT=Path(__file__).resolve().parents[2]
SUITE=ROOT/'outputs/catalog_coverage_20261118'
BASE=SUITE/'paired_120'
PLAN=json.loads((BASE/'experiment_plan.json').read_text())
PROTOCOL=json.loads((BASE/'protocol.json').read_text())


def dump(path,data):
    tmp=path.with_suffix('.tmp');tmp.write_text(json.dumps(data,ensure_ascii=False,indent=2)+'\n');tmp.replace(path)


def main():
    adopt=int(os.environ.get('CATALOG_ADOPT_PID','0'))
    if adopt:
        status=json.loads((SUITE/'suite_status.json').read_text());history=status['blocks']
        record=history[-1];out=ROOT/record['directory']
        while True:
            process=Path(f'/proc/{adopt}/stat')
            if not process.exists() or process.read_text().split(') ',1)[1].startswith('Z'):break
            path=out/'completed_trials.txt'
            record['completed']=int(path.read_text()) if path.exists() else 0
            status['completed']=sum(b['completed'] for b in history)
            status['attempted']=status['completed']+status['exceptions'];dump(SUITE/'suite_status.json',status)
            time.sleep(2)
        rows=json.loads((out/'trial_records.json').read_text());record['completed']=len(rows)
        start=record['start']+len(rows)
        if start<=record['stop']:
            local=len(rows)+1;error=json.loads((out/f'infrastructure_failure_{local:02d}.json').read_text())
            record['exceptions'].append(dict(scheduled_trial=start,local_trial=local,error=error['error']));start+=1
        status['exceptions']=sum(len(b['exceptions']) for b in history)
        status['completed']=sum(b['completed'] for b in history);status['attempted']=status['completed']+status['exceptions']
        status['supervision']='Detached supervisor adopted the running block without restarting its robot process.'
        dump(SUITE/'suite_status.json',status)
    else:
        original_rows=json.loads((BASE/'trial_records.json').read_text())
        assert len(original_rows)==25
        failure=json.loads((BASE/'infrastructure_failure_26.json').read_text())
        assert failure['trial']['global_trial']==26
        history=[dict(directory=str(BASE.relative_to(ROOT)),start=1,completed=25,
                      exceptions=[dict(scheduled_trial=26,local_trial=26,error=failure['error'])])]
        status=dict(planned=120,completed=25,exceptions=1,attempted=26,blocks=history)
        dump(SUITE/'suite_status.json',status);start=27
    while start<=120:
        stop=min(start+23,120)
        out=SUITE/f'continue_{start:03d}_{stop:03d}';out.mkdir()
        subset=[]
        for number in range(start,stop+1):
            row=dict(PLAN['trials'][number-1]);row['scheduled_trial']=number;row['global_trial']=len(subset)+1;subset.append(row)
        plan=dict(PLAN,trials=subset,planned_trials=len(subset),schedule_parent=str(BASE/'experiment_plan.json'))
        dump(out/'experiment_plan.json',plan)
        for name in ['environment.launch','planner_alias.yaml','evaluation_protocol.json','catalog_coverage.json','scene_setup_audit.json']:
            shutil.copy2(BASE/name,out/name)
        protocol=dict(PROTOCOL)
        protocol['plan_sha256']=hashlib.sha256((out/'experiment_plan.json').read_bytes()).hexdigest()
        dump(out/'protocol.json',protocol)
        record=dict(directory=str(out.relative_to(ROOT)),start=start,stop=stop,completed=0,exceptions=[])
        history.append(record);status['active']=record['directory'];dump(SUITE/'suite_status.json',status)
        print('START BLOCK',start,stop,flush=True)
        with (out/'supervisor.log').open('w') as log:
            proc=subprocess.Popen(['bash','scripts/part_grasp/run.sh',str(out),'11639'],cwd=ROOT,
                stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
            last_progress=time.monotonic();last_count=0
            while proc.poll() is None:
                time.sleep(2)
                path=out/'completed_trials.txt';count=int(path.read_text()) if path.exists() else 0
                if count!=last_count:
                    last_count=count;last_progress=time.monotonic();record['completed']=count
                    status['completed']=sum(b['completed'] for b in history)
                    status['attempted']=status['completed']+status['exceptions'];dump(SUITE/'suite_status.json',status)
                    print('COMPLETE',start+count-1,'TOTAL',status['attempted'],'/120',flush=True)
                if time.monotonic()-last_progress>300:
                    record['watchdog']='No trial completed for 300 s; process group terminated, attempt retained as interrupted.'
                    os.killpg(proc.pid,signal.SIGTERM)
                    try:proc.wait(timeout=20)
                    except subprocess.TimeoutExpired:os.killpg(proc.pid,signal.SIGKILL)
                    break
        path=out/'trial_records.json';rows=json.loads(path.read_text()) if path.exists() else []
        record['completed']=len(rows);record['exit_code']=proc.wait()
        next_number=start+len(rows)
        if len(rows)<len(subset):
            local=len(rows)+1;errorfile=out/f'infrastructure_failure_{local:02d}.json'
            if not errorfile.exists():
                raise RuntimeError(f'Block {start} stopped without per-trial evidence; inspect {out}')
            error=json.loads(errorfile.read_text())
            record['exceptions'].append(dict(scheduled_trial=next_number,local_trial=local,error=error['error']))
            print('RETAIN EXCEPTION',next_number,error['error'],flush=True)
            next_number+=1
        status['completed']=sum(b['completed'] for b in history)
        status['exceptions']=sum(len(b['exceptions']) for b in history)
        status['attempted']=status['completed']+status['exceptions'];dump(SUITE/'suite_status.json',status)
        start=next_number
    status['active']=None;status['finished']=True;dump(SUITE/'suite_status.json',status)
    print('SCHEDULE FINISHED',status['completed'],'completed,',status['exceptions'],'retained exceptions',flush=True)


if __name__=='__main__':main()
