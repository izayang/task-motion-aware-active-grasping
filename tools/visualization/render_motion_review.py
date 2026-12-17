"""Render matched recorded executions for the stationary-scene diagnosis."""
import argparse
import html
import json
from pathlib import Path
import subprocess
import sys
import pybullet as p

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'scripts/part_grasp'))
import render as replay

NAMES={'restored':'Recovery + known table','hand_sweep':'Add gripper approach score','full_motion':'Add full-arm path score',
       'motion_repair':'Full-arm score + limited alternatives','table_proposals':'Gripper score + table-aware proposals',
       'combined_proposals_motion':'Proposal refinement + full-arm cost',
       'combined_surface_preference':'Combined + surface contact preference',
       'directions':'Task-driven views + direction diversity',
       'contact_refinement':'Task-driven views + pose refinement',
       'conditional_candidates':'Rerank stable alternatives after a blocked grasp'}
replay.METHODS.update(NAMES)


def main():
    ap=argparse.ArgumentParser(description=__doc__);ap.add_argument('batch',type=Path)
    ap.add_argument('--trials',nargs='+',type=int,required=True);args=ap.parse_args()
    b=args.batch.resolve();out=b/'videos';out.mkdir(exist_ok=True)
    rows={r['global_trial']:r for r in json.loads((b/'analysis/records.json').read_text())}
    review=b/'analysis/disturbance_review.json'
    excluded={r['global_trial'] for r in json.loads(review.read_text())['cases']
              if r['decision']=='not_accepted_as_undisturbed_task_success'} if review.exists() else set()
    manifest=[];p.connect(p.DIRECT)
    try:
        for n in args.trials:
            r=rows[n];dest=out/f'trial_{n:02d}.mp4'
            view=dict(r,method=r['ablation_arm'])
            if n in excluded:
                view['method']=f'disturbed_{n}'
                replay.METHODS[view['method']]=NAMES[r['ablation_arm']]+' | Rejected for preclosure disturbance'
            thumbs=replay.render(view,dest,b)
            thumbs[-1].save(dest.with_suffix('.jpg'))
            subprocess.run(['ffmpeg','-v','error','-i',str(dest),'-f','null','-'],check=True)
            manifest.append(dict(trial=n,path=str(dest),arm=r['ablation_arm'],object=r['object_name'],
                task=r['part_task_name'],condition=r['scene_id'],physical_success=r['physical_success'],
                primary_part_success=r['primary_part_success'],task_wall_s=r['total_task_s'],
                excluded_due_to_preclosure_disturbance=n in excluded,
                sha256=replay.sha(dest),decode_verified=True,
                playback='1x recorded physics time; measured task wall time is separately labelled',
                selection='Posthoc explanations including failures; success rates use all registered trials'))
            (out/'manifest.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2)+'\n')
            print(dest,flush=True)
    finally:p.disconnect()
    cards=''.join(f'<article><h2>#{m["trial"]} {html.escape(m["object"])} · {html.escape(m["task"])} · {NAMES[m["arm"]]}</h2><p>Pickup {"Success" if m["physical_success"] else "Failure"}, Part audit {"Pass" if m["primary_part_success"] else "Fail"}, Elapsed {m["task_wall_s"]:.2f} s. {"Preclosure disturbance disqualifies this trial." if m["excluded_due_to_preclosure_disturbance"] else ""}</p><video controls preload="metadata" poster="trial_{m["trial"]:02d}.jpg" src="trial_{m["trial"]:02d}.mp4"></video></article>' for m in manifest)
    page='''<!doctype html><html lang="en"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>Approach and closure diagnostics</title><style>body{max-width:1500px;margin:25px auto;padding:0 20px;font-family:system-ui;line-height:1.6;background:#edf1f6;color:#172439}main{display:grid;grid-template-columns:repeat(auto-fit,minmax(480px,1fr));gap:20px}article{background:white;border-radius:12px;padding:16px}h1{font-size:26px}h2{font-size:18px}video{width:100%;background:#101925}p{margin:8px 0}@media(max-width:550px){main{grid-template-columns:1fr}}</style><h1>Approach and closure · Recorded states</h1><p>Every arm uses the same settling procedure, known table, active vision policy and grasp network. The examples include improvements and failures. The aggregate report covers all registered trials.</p><p>Playback follows the recorded physics steps at 1×. Titles give measured search and execution times, including compute delays. Green shows allowed regions observed by that time.</p><main>CARDS</main></html>'''
    (out/'index.html').write_text(page.replace('CARDS',cards))


if __name__=='__main__':main()
