"""Replay the preregistered cup layout for both instructions and both systems."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import sys
import tempfile

import imageio.v2 as imageio
import numpy as np
from PIL import Image, ImageDraw, ImageFont
import pybullet as p

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'runtime/occlusion_v2'))
from replay import Replay

FONT = '/usr/share/fonts/truetype/dejavu/DejaVuSans.ttf'
TITLE = ImageFont.truetype(FONT,21)
SMALL = ImageFont.truetype(FONT,15)
FPS = 8
SPEED = 2


def read(path):
    return json.loads(path.read_text())


def camera(target,distance,width,height):
    view=p.computeViewMatrixFromYawPitchRoll(target,distance,42,-25,0,2)
    proj=p.computeProjectionMatrixFOV(45,width/height,.02,3.)
    matrix=np.array(proj).reshape(4,4,order='F') @ np.array(view).reshape(4,4,order='F')
    def pixel(xyz):
        clip=matrix @ np.r_[xyz,1.]
        uv=clip[:2]/clip[3]
        return (int((1+uv[0])*width/2),int((1-uv[1])*height/2))
    def render():
        rgba=p.getCameraImage(width,height,view,proj,renderer=p.ER_TINY_RENDERER)[2]
        return Image.fromarray(np.asarray(rgba,dtype=np.uint8).reshape(height,width,4)[:,:,:3])
    return render,pixel


def render_cell(run, row, verdict, rec, dest, title=None):
    physics=run/rec['physics_file']
    assert hashlib.sha256(physics.read_bytes()).hexdigest()==verdict['physics_sha256']
    frames=[json.loads(line) for line in physics.read_text().splitlines()]
    epochs=np.array([f['epoch_s'] for f in frames])
    start=row['phase_events'][0]['epoch_s']
    end=row['phase_events'][-1]['epoch_s']
    overview,wide_xy=camera([.38,0,.43],1.12,320,216)
    close,close_xy=camera(frames[0]['objects'][0][0],.37,240,216)
    world=Replay(row['config'])
    if title is None:
        title='Upstream ActiveGrasp' if row['method']=='original' else 'Focused · motion weight 0.25'
    part='Mug handle' if row['part_task']=='handle' else 'Mug body'
    direction={'unconstrained':'','top':'  /  Top approach','side':'  /  Side approach'}[row['task']]
    decisions=[]
    if row['method']!='original':
        motion_starts=[e['epoch_s'] for e in row['phase_events'] if e['phase']=='observation_motion']
        selected=[d for d in row['path_decisions'] if d['chosen'] is not None]
        assert len(motion_starts)==len(selected)
        for t,d in zip(motion_starts,selected):
            decisions.append((t,np.asarray(d['poses'][d['chosen']])[:3,3]))
    with imageio.get_writer(str(dest),fps=FPS,codec='libx264',macro_block_size=1,
                            ffmpeg_params=['-threads','1','-movflags','+faststart']) as writer:
        for t in np.arange(0,end-start+1.,SPEED/FPS):
            epoch=min(start+t,end)
            i=int(np.clip(epochs.searchsorted(epoch,'right')-1,0,len(frames)-1))
            f=frames[i]
            world.apply(f)
            wide, detail=overview(),close()
            wdraw,ddraw=ImageDraw.Draw(wide),ImageDraw.Draw(detail)
            trail=[wide_xy(a['camera_link_xyz']) for a in frames[:i+1:6]
                   if a['phase'] in ('observation','observation_motion','view_planning')]
            if len(trail)>1:
                wdraw.line(trail,fill='#007e91',width=3)
            goal=next((g for moment,g in reversed(decisions) if moment<=epoch),None)
            if goal is not None and f['phase'] in ('observation','observation_motion','view_planning'):
                x,y=wide_xy(goal)
                wdraw.rectangle((x-4,y-4,x+4,y+4),outline='#e08222',width=2)
            for c in f['contacts']:
                if (c['body_a'],c['body_b'])==(f['robot_uid'],f['target_uid']):
                    link,point=c['link_a'],c['point_b']
                elif (c['body_b'],c['body_a'])==(f['robot_uid'],f['target_uid']):
                    link,point=c['link_b'],c['point_a']
                else:continue
                if link in (9,10):
                    x,y=close_xy(point)
                    ddraw.ellipse((x-3,y-3,x+3,y+3),fill='#f2cc37',outline='#252525')
            cell=Image.new('RGB',(560,300),'#f5f4f0')
            draw=ImageDraw.Draw(cell)
            draw.text((8,2),title+'  /  '+part+direction,font=TITLE,fill='#182124')
            cell.paste(wide,(0,36));cell.paste(detail,(320,36))
            draw.text((8,255),f"Task time {epoch-start:.1f} s     Camera path (teal) · Finger contacts (yellow)",font=SMALL,fill='#223438')
            if t>=end-start:
                label=('Part and direction passed' if direction else 'Correct part') if verdict['task_success'] else 'Task incomplete'
            else:
                label={'initialization':'Start','observation':'Observe','observation_motion':'Move camera',
                       'view_planning':'Choose view','grasp_validation':'Check grasp','grasp_execution':'Grasp execution',
                       'finished':'End'}.get(f['phase'],f['phase'])
            draw.text((8,276),label+('    Selected view (orange)' if decisions else '')+'    ·    Recorded replay 2×',font=SMALL,fill='#223438')
            writer.append_data(np.asarray(cell))
    return (end-start+1)/SPEED


def measure_layouts(run):
    """Replay the initial state and render it with/without the registered screens."""
    rows=read(run/'trial_records.json')
    recs={r['trial']+1:r for r in read(run/'state_recordings.json')}
    layouts={}
    p.connect(p.DIRECT)
    try:
        for row in rows:
            scene=row['scene_id']
            if scene in layouts:continue
            rec=recs[row['global_trial']]
            with (run/rec['physics_file']).open() as stream:
                frame=json.loads(next(stream))
            replay=Replay(row['config'])
            replay.apply(frame)
            measured,_=replay.visibility()
            layouts[scene]=dict(measured,source_trial=row['global_trial'],parent_band=row['parent_band'])
    finally:p.disconnect()
    (run/'layout_visibility.json').write_text(json.dumps(layouts,indent=2)+'\n')


def make_comparison(run, name, instructions):
    rows=read(run/'trial_records.json')
    audited={r['trial']:r for r in read(run/'audited_trials.json')}
    recs={r['trial']+1:r for r in read(run/'state_recordings.json')}
    scene=next(r['scene_id'] for r in rows if r['cohort']=='instruction')
    out=run/'videos';out.mkdir(exist_ok=True)
    dest=out/(name+'.mp4')
    with tempfile.TemporaryDirectory(dir=out) as temp:
        clips, durations, trials=[], [], []
        p.connect(p.DIRECT)
        try:
            for part,direction in instructions:
                for arm in ('original','focused_025'):
                    row=next(r for r in rows if r['ablation_arm']==arm and r['scene_id']==scene
                             and r['part_task']==part and r['task']==direction and r['cohort']!='repeat')
                    i=row['global_trial'];trials.append(i)
                    path=Path(temp)/f'{i}.mp4'
                    durations.append(render_cell(run,row,audited[i],recs[i],path))
                    clips.extend(['-i',str(path)])
        finally:
            p.disconnect()
        pad=';'.join(f'[{i}:v]tpad=stop_mode=clone:stop_duration=60[v{i}]' for i in range(4))
        stack='[v0][v1][v2][v3]xstack=inputs=4:layout=0_0|w0_0|0_h0|w0_h0[grid]'
        tmp=Path(temp)/'comparison.mp4'
        subprocess.run(['ffmpeg','-v','error',*clips,'-filter_complex',pad+';'+stack,'-map','[grid]',
            '-t',str(max(durations)),'-c:v','libx264','-threads','2','-pix_fmt','yuv420p',
            '-movflags','+faststart',str(tmp)],check=True)
        subprocess.run(['ffmpeg','-v','error','-i',str(tmp),'-f','null','-'],check=True)
        tmp.replace(dest)
    (out/(name+'_source.json')).write_text(json.dumps(dict(scene=scene,trials=trials,playback_speed=SPEED,
        sha256=hashlib.sha256(dest.read_bytes()).hexdigest()),indent=2)+'\n')


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run',type=Path)
    parser.add_argument('--measure-layouts',action='store_true')
    args=parser.parse_args()
    if args.measure_layouts:measure_layouts(args.run.resolve())
    else:
        make_comparison(args.run.resolve(),'cup_instructions',[('handle','unconstrained'),('body','unconstrained')])
        make_comparison(args.run.resolve(),'cup_directions',[('body','top'),('body','side')])
