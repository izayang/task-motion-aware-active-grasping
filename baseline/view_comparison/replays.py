"""Render the two already selected historical pairs from their recorded physics."""
import json
from pathlib import Path
import subprocess
import sys
import tempfile

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(ROOT / 'tools/reporting'))
from render_proposal_demo import render_cell, read, p, SPEED


def main():
    run = ROOT / 'outputs/strict_main_20261127/batch1'
    records = read(run / 'trial_records.json')
    audits = {r['trial']: r for r in read(run / 'audited_trials.json')}
    files = {r['trial']+1: r for r in read(run / 'state_recordings.json')}
    sources = []
    for case in [210,194]:
        lengths = []
        title = f'case_{case}_G4_G2'
        with tempfile.TemporaryDirectory(dir=HERE) as work:
            work = Path(work)
            p.connect(p.DIRECT)
            try:
                for arm,label in [('G4','G4 · Contact score'),('G2','G2 · Geometry')]:
                    r = next(x for x in records if x['case_id']==case and x['ablation_arm']==arm)
                    index = r['global_trial']
                    lengths.append(render_cell(run,r,audits[index],files[index],work/(arm+'.mp4'),title=label))
                    sources.append(dict(case=case, arm=arm, seed=r['run_seed'], trial=index, stage='strict_main/batch1',
                                        result=audits[index]['result'], task_success=audits[index]['task_success'],
                                        physics_sha256=audits[index]['physics_sha256']))
            finally:
                p.disconnect()
            args = ['ffmpeg','-y','-v','error','-i',str(work/'G4.mp4'),'-i',str(work/'G2.mp4'),
                    '-filter_complex','[0:v]tpad=stop_mode=clone:stop_duration=90[a];[1:v]tpad=stop_mode=clone:stop_duration=90[b];[a][b]hstack[o]',
                    '-map','[o]','-t',str(max(lengths)),'-c:v','libx264','-threads','2','-pix_fmt','yuv420p',
                    '-movflags','+faststart',str(work/(title+'.mp4'))]
            subprocess.run(args,check=True)
            subprocess.run(['ffmpeg','-v','error','-i',args[-1],'-f','null','-'],check=True)
            Path(args[-1]).replace(HERE/(title+'.mp4'))
    (HERE/'replay_sources.json').write_text(json.dumps(dict(playback_speed=SPEED, records=sources),indent=2)+'\n')


if __name__ == '__main__':
    main()
