"""Render illustrative catalog cases from recorded states; no simulation reruns."""
import html
import json
import sys
from pathlib import Path

import pybullet as p

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'scripts/part_grasp'))
sys.path.insert(0,str(ROOT/'third_party/robot_helpers'))
import render_focused
import summarize_catalog  # concise, accurate comparator names


def choose(rows,oid,task,success):
    pool=[r for r in rows if r['method']==summarize_catalog.FOCUSED and r['object_id']==oid and r['part_task']==task and r['primary_part_success']==success]
    if not pool:return None
    pool.sort(key=lambda r:r['total_task_s'])
    return pool[len(pool)//2]


def main():
    base=ROOT/'outputs/catalog_coverage_20261118/combined'
    rows=json.loads((base/'analysis/evaluation_records.json').read_text())
    out=base/'videos';out.mkdir(exist_ok=True)
    targets=[('025_mug','body',True),('025_mug','body',False),
             ('043_phillips_screwdriver','metal',True),('048_hammer','head',True),
             ('033_spatula','handle',True),('033_spatula','paddle',False),
             ('polyhaven_wooden_spoon','handle',True),('polyhaven_wooden_spoon','bowl',False),
             ('006_mustard_bottle','cap',True)]
    selected=[r for spec in targets if (r:=choose(rows,*spec)) is not None]
    # Show an adverse paired cup case when present, rather than selecting clips
    # that make the current scoring arm look uniformly better.
    adverse=next((r for r in rows if r['method']==summarize_catalog.FOCUSED and r['object_id']=='025_mug' and r['part_task']=='body' and not r['primary_part_success'] and any(b['method']==summarize_catalog.BASELINE and b['primary_part_success'] and all(b[k]==r[k] for k in ('scene_id','part_task','repeat')) for b in rows)),None)
    if adverse:
        selected=[adverse if r['object_id']=='025_mug' and r['part_task']=='body' and not r['primary_part_success'] else r for r in selected]
    # Add the paired comparator of the cup outer-wall failure, showing neither arm only by its best clip.
    fail=next((r for r in selected if r['object_id']=='025_mug' and not r['primary_part_success']),None)
    if fail:
        pair=next((r for r in rows if r['method']==summarize_catalog.BASELINE and all(r[k]==fail[k] for k in ('scene_id','part_task','repeat'))),None)
        if pair:selected.append(pair)
    manifest=[];p.connect(p.DIRECT)
    try:
        for r in selected:
            scheduled=r['global_trial'];local=dict(r,global_trial=r['block_trial'])
            local['part_task_name']=r['part_task_name']+f' (Registration {scheduled})'
            dest=out/f'catalog_trial_{scheduled:03d}.mp4'
            entry=render_focused.render_one(local,ROOT/r['block_directory'],dest)
            entry.update(trial=scheduled,block_trial=r['block_trial'],method=r['method'],object=r['object_id'],task=r['part_task'],title=f"{r['object_name']} / {r['part_task_name']}")
            manifest.append(entry);(out/'manifest.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2)+'\n')
            print('Rendered',scheduled,entry['primary_success'],dest,flush=True)
    finally:p.disconnect()
    options=''.join(f'<option value="{Path(r["path"]).name}">{html.escape(r["title"])} · {"Audit passed" if r["primary_success"] else "Audit failed"} · {"Focused score" if r["method"]==summarize_catalog.FOCUSED else "Earlier score"} · Registration {r["trial"]}</option>' for r in manifest)
    cards=''.join(f'<li><a href="{Path(r["path"]).name}">{html.escape(r["title"])} · Registration {r["trial"]}</a> · Pickup {r["physical_success"]}, Part {r["primary_success"]}, {r["task_seconds"]:.2f} s</li>' for r in manifest)
    page='''<!doctype html><html lang="en"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>Six-object replay</title><style>body{font-family:system-ui;max-width:1100px;margin:24px auto;padding:0 16px;line-height:1.6;color:#18212d;background:#f6f8fa}video{width:100%;background:#101925}select{font:inherit;max-width:100%;padding:9px}a{color:#165abd}h1{font-size:24px}small{display:block}</style><nav><a href="../cloud.preview.html">① Point cloud</a> <a href="../tsdf.preview.html">② TSDF</a> <a href="../candidates.preview.html">③ Candidates</a></nav><h1>Six objects · Recorded states</h1><p>Selected examples include successes and failures. The report retains all 120 registrations. Both policies use the faster backend. The earlier score differs from upstream ActiveGrasp.</p><label>Select case <select id="case">OPTIONS</select></label><video id="video" controls preload="metadata" src="FIRST"></video><small>Frames follow recorded wall time including computation, with a one-second final hold. Green marks allowed labels received at that frame. Titles include registration and batch IDs.</small><p>After a stable lift, each finger needs at least 80% on-target normal force in every frame of the final 0.5 s, with a 5 mm tolerance. This engineering measure lacks physical calibration.</p><p><strong>Inner and outer walls have similar mapping distances near the mug rim. Passing the outer-wall check can still leave contact ambiguous.</strong></p><ul>CARDS</ul><script>document.getElementById('case').addEventListener('change',e=>{const v=document.getElementById('video');v.pause();v.src=e.target.value;v.load()})</script></html>'''
    (out/'index.html').write_text(page.replace('OPTIONS',options).replace('CARDS',cards).replace('FIRST',Path(manifest[0]['path']).name))
    link=ROOT/'outputs/process_visualization_20261118/catalog-videos'
    if not link.exists():link.symlink_to(out,target_is_directory=True)


if __name__=='__main__':main()
