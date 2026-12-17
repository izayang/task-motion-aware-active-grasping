"""Render recorded state comparisons; no new physics and no idealized trajectories."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import imageio.v2 as imageio
import numpy as np
from PIL import Image, ImageDraw, ImageFont
import pybullet as p

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'runtime/occlusion_v2'))
from replay import Replay

FONT='/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf'
NORMAL=ImageFont.truetype(FONT,17)
SMALL=ImageFont.truetype(FONT,14)
TITLE=ImageFont.truetype(FONT,24)
LABELS={'original':'Upstream ActiveGrasp','current_relaxed':'Development · Full checks',
        'author_aligned':'Development · Original executor'}


def sha(path): return hashlib.sha256(path.read_bytes()).hexdigest()


def render(row,dest):
    source=Path(row['source_state_file']); assert sha(source)==row['state_sha256']
    frames=[json.loads(line) for line in source.read_text().splitlines()]
    physics=[json.loads(line) for line in Path(row['physics_file']).read_text().splitlines()]
    phases={f['step']:f['phase'] for f in physics}
    world=Replay(row['config']); thumbs=[]
    with imageio.get_writer(str(dest),fps=10,codec='libx264',quality=7,
            ffmpeg_params=['-movflags','+faststart']) as writer:
        for index,f in enumerate(frames):
            world.apply(f)
            canvas=Image.new('RGB',(640,720),(19,27,39));draw=ImageDraw.Draw(canvas)
            draw.text((12,3),LABELS[row['method']],font=TITLE,fill='white')
            draw.text((12,34),f"{row['object_name']}  |  {row['scene_id'].split('_yaw')[-1]}°  |  Trial  {row['global_trial']} trials",font=NORMAL,fill='white')
            draw.text((12,57),f"Final pickup {'Success' if row['physical_success'] else 'Failure'}  |  Search + execution {row['total_task_s']:.1f}s  |  {row['vgn_calls']} frames",font=NORMAL,fill=(200,222,240))
            canvas.paste(Image.fromarray(world.external(640,350,[.34,0,.42],1.25)),(0,84))
            canvas.paste(Image.fromarray(world.camera.get_image()[0]),(0,434))
            canvas.paste(Image.fromarray(world.external(320,240,[.50,0,.26],.48)),(320,434))
            draw=ImageDraw.Draw(canvas)
            for x,label in [(8,'Wrist view'),(328,'Grasp detail')]:
                draw.rectangle((x-3,436,x+112,461),fill=(19,27,39));draw.text((x,437),label,font=SMALL,fill='white')
            draw.text((8,677),f"Sim {f['step']/60:.1f}s | {phases.get(f['step'],'initialization')} | Lift {f['target_lift_m']*100:.1f}cm",font=SMALL,fill='white')
            draw.text((8,699),'Unconstrained pickup · Recorded states at 1× simulation time',font=SMALL,fill=(200,222,240))
            writer.append_data(np.asarray(canvas))
            if index in (0,len(frames)//2,len(frames)-1):thumbs.append(canvas.copy())
    return len(frames)/10,thumbs


def main():
    pa=argparse.ArgumentParser();pa.add_argument('run',type=Path);pa.add_argument('--pairs',nargs='+',required=True);a=pa.parse_args()
    base=a.run.resolve(); out=base/'videos';out.mkdir(exist_ok=True)
    rows={r['global_trial']:r for r in json.loads((base/'analysis/records.json').read_text())}
    pairs=[tuple(map(int,x.split(':'))) for x in a.pairs]
    durations={};thumbs={};p.connect(p.DIRECT)
    try:
        for index in sorted({i for pair in pairs for i in pair}):
            dest=out/f'trial_{index:02d}.mp4'
            if dest.exists():
                durations[index]=len(Path(rows[index]['source_state_file']).read_text().splitlines())/10
                continue
            durations[index],thumbs[index]=render(rows[index],dest)
            print('rendered',index,flush=True)
    finally:p.disconnect()
    manifest=[]
    for left,right in pairs:
        assert rows[left]['scene_id']==rows[right]['scene_id']
        dest=out/f'pair_{left:02d}_{right:02d}.mp4';duration=max(durations[left],durations[right])+1
        if not dest.exists():
            filters=(f'[0:v]tpad=stop_mode=clone:stop_duration={duration-durations[left]:.2f}[l];'
                f'[1:v]tpad=stop_mode=clone:stop_duration={duration-durations[right]:.2f}[r];[l][r]hstack=inputs=2[v]')
            subprocess.run(['ffmpeg','-v','error','-i',str(out/f'trial_{left:02d}.mp4'),'-i',str(out/f'trial_{right:02d}.mp4'),
                '-filter_complex',filters,'-map','[v]','-t',str(duration),'-c:v','libx264','-crf','21','-pix_fmt','yuv420p','-movflags','+faststart',str(dest)],check=True)
        subprocess.run(['ffmpeg','-v','error','-i',str(dest),'-f','null','-'],check=True)
        if left in thumbs and right in thumbs:
            sheet=Image.new('RGB',(1280,2160))
            for i in range(3):sheet.paste(thumbs[left][i],(0,720*i));sheet.paste(thumbs[right][i],(640,720*i))
            sheet.resize((768,1296)).save(dest.with_suffix('.jpg'))
        manifest.append(dict(trials=[left,right],video=str(dest),sha256=sha(dest),decode_verified=True,
            left=rows[left]['method'],right=rows[right]['method'],
            sources=[dict(file=rows[i]['source_state_file'],sha256=rows[i]['state_sha256']) for i in [left,right]],
            playback='1x simulation time, short run freezes at end; wall time is labelled separately',
            selection='Representative paired scene; all outcomes retained in the report. No part conditioning.'))
        print('pair',dest,flush=True)
    (out/'manifest.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2)+'\n')


if __name__=='__main__':main()
