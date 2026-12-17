"""Wall-time-aligned replay of measured trials, with explicit primary metric.

No new simulation is run. Two clips may be stacked only for a matched scene,
task and repeat. Logged epoch times drive resampling, including compute pauses.
"""
import argparse,json,subprocess
from pathlib import Path
import imageio.v2 as imageio
import numpy as np
import pybullet as p
from PIL import Image,ImageDraw
from render import Replay,sha,label_panel,TITLE,NORMAL,SMALL
from summarize_focused import NAMES


def render_one(row,base,dest):
    path=Path(row['source_state_file']);assert sha(path)==row['state_sha256']
    frames=[json.loads(s) for s in path.read_text().splitlines()]
    physics=[json.loads(s) for s in Path(row['physics_file']).read_text().splitlines()]
    by_step={f['step']:f for f in physics}
    epochs=np.array([by_step[f['step']]['epoch_s'] for f in frames])
    observed=np.load(base/f"observations_{row['global_trial']:02d}.npz")
    end=row['phase_events'][-1]['epoch_s'];start=end-row['total_task_s']
    world=Replay(row['config']);thumbs=[]
    ticks=np.arange(0,row['total_task_s']+1.,.1)
    with imageio.get_writer(str(dest),fps=10,codec='libx264',quality=7,
                           ffmpeg_params=['-movflags','+faststart']) as writer:
        for index,t in enumerate(ticks):
            epoch=min(start+t,end);i=max(0,min(len(frames)-1,int(np.searchsorted(epochs,epoch,side='right')-1)))
            frame=frames[i];world.apply(frame)
            j=int(np.searchsorted(observed['epochs'],epoch,side='right')-1)
            canvas=Image.new('RGB',(960,720),(19,27,39));draw=ImageDraw.Draw(canvas)
            draw.text((12,4),NAMES[row['method']],font=TITLE,fill='white')
            task=row['part_task_name']
            draw.text((12,38),f"{row['object_name']} · {task} | Trial {row['global_trial']} | Any direction",font=NORMAL,fill='white')
            status='Pass' if row['primary_part_success'] else 'Fail'
            draw.text((12,64),f"Stable pickup {'Success' if row['physical_success'] else 'Failure'}, Part audit {status} | Elapsed {row['total_task_s']:.2f} s",font=NORMAL,fill=(205,225,240))
            canvas.paste(Image.fromarray(world.external(640,390,[.34,0,.40],1.2)),(0,94))
            canvas.paste(Image.fromarray(world.external(320,390,[.50,0,.26],.45)),(640,94))
            canvas.paste(Image.fromarray(world.camera.get_image()[0]),(0,480))
            if j>=0:canvas.paste(label_panel(observed['depths'][j],observed['labels'][j],row['allowed_parts']),(320,480))
            draw=ImageDraw.Draw(canvas)
            for x,label in [(8,'Wrist camera replay'),(328,'Latest sensor input')]:
                draw.rectangle((x-4,482,x+190,508),fill=(19,27,39));draw.text((x,484),label,font=SMALL,fill='white')
            draw.text((652,495),f"Task time {min(t,row['total_task_s']):.1f} s",font=NORMAL,fill='white')
            draw.text((652,526),f"Fused frames {max(j+1,0)} / {row['vgn_calls']}",font=NORMAL,fill='white')
            draw.text((652,557),'Green · Visible target',font=SMALL,fill=(40,215,124))
            draw.text((652,582),'Orange · Other parts',font=SMALL,fill=(225,151,61))
            draw.text((652,614),'Incidental contact allowed',font=SMALL,fill='white')
            draw.text((652,640),'Per finger per frame ≥80%',font=SMALL,fill='white')
            draw.text((652,665),'5 mm tolerance · Final 0.5 s',font=SMALL,fill='white')
            draw.text((652,693),'Wall time · 10 Hz',font=SMALL,fill=(205,225,240))
            writer.append_data(np.asarray(canvas))
            if index in (0,len(ticks)//2,len(ticks)-1):thumbs.append(canvas.copy())
    sheet=Image.new('RGB',(960,720*len(thumbs)))
    for i,im in enumerate(thumbs):sheet.paste(im,(0,720*i))
    sheet.save(dest.with_suffix('.jpg'))
    subprocess.run(['ffmpeg','-v','error','-i',str(dest),'-f','null','-'],check=True)
    return dict(trial=row['global_trial'],path=str(dest),sha256=sha(dest),
        input_state_sha256=row['state_sha256'],decode_verified=True,
        playback='10 Hz resampling by recorded wall epoch; start inferred as finished epoch minus measured task duration',
        primary_success=row['primary_part_success'],physical_success=row['physical_success'],
        task_seconds=row['total_task_s'],selection='Posthoc explanatory case, not overall performance estimate')


def main():
    ap=argparse.ArgumentParser();ap.add_argument('run',type=Path)
    ap.add_argument('--pairs',nargs='+',type=int,required=True,help='Adjacent trial IDs form matched pairs')
    args=ap.parse_args();assert len(args.pairs)%2==0
    base=args.run.resolve();out=base/'videos';out.mkdir(exist_ok=True)
    rows={r['global_trial']:r for r in json.loads((base/'analysis/evaluation_records.json').read_text())}
    for a,b in zip(args.pairs[::2],args.pairs[1::2]):
        assert all(rows[a][k]==rows[b][k] for k in ('scene_id','part_task','repeat'))
    manifest=[];p.connect(p.DIRECT)
    try:
        for trial in dict.fromkeys(args.pairs):
            dest=out/f'trial_{trial:02d}_wall.mp4'
            manifest.append(render_one(rows[trial],base,dest));print(dest,flush=True)
    finally:p.disconnect()
    for a,b in zip(args.pairs[::2],args.pairs[1::2]):
        dest=out/f'pair_{a:02d}_{b:02d}_wall.mp4'
        duration=max(rows[a]['total_task_s'],rows[b]['total_task_s'])+1
        subprocess.run(['ffmpeg','-y','-v','error','-i',str(out/f'trial_{a:02d}_wall.mp4'),
            '-i',str(out/f'trial_{b:02d}_wall.mp4'),'-filter_complex',
            '[0:v]tpad=stop_mode=clone:stop_duration=120[a];[1:v]tpad=stop_mode=clone:stop_duration=120[b];[a][b]hstack=inputs=2[v]',
            '-map','[v]','-t',str(duration),'-c:v','libx264','-crf','20','-pix_fmt','yuv420p','-movflags','+faststart',str(dest)],check=True)
        subprocess.run(['ffmpeg','-v','error','-i',str(dest),'-f','null','-'],check=True)
        manifest.append(dict(left=a,right=b,path=str(dest),sha256=sha(dest),decode_verified=True,
            paired_scene=True,selection='Explanatory paired video; shorter trial holds final frame'))
    (out/'focused_manifest.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2)+'\n')


if __name__=='__main__':main()
