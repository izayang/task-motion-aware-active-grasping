"""Render actual recorded arm execution; never animate predicted success."""
import argparse,json
from pathlib import Path
import imageio.v2 as imageio
import pybullet as p
from PIL import Image
import render as replay_render
from contact_success import primary_success

replay_render.METHODS.update({
 'execution_baseline':'Visible obstacle checks + first feasible grasp',
 'execution_recovery':'Stable alternatives after failure, fewer retries',
 'execution_duration':'Same candidates ranked by estimated action time',
 'vgn_region':'VGN + Part region NBV',
 'gg_diffusion_region':'GraspGen Standard sampling + region NBV',
 'gg_part_region':'GraspGen Part-guided sampling + region NBV',
 'gg_part_contact':'GraspGen Part proposals + contacts NBV',
 'gg_part_geometry':'GraspGen Part proposals + geometry NBV',
 'gg_region_retry':'Region NBV + planning fallback',
 'gg_contact_retry':'Contact NBV + planning fallback',
 'gg_verify_retry':'Predicted contact verification + fallback',
 'gg_contact_complete':'Contact NBV + full approach + fallback',
 'gg_region_complete':'Region NBV + full approach + fallback',
 'gg_verify_complete':'Contact verification + full approach + fallback',
 'gg_contact_feedback':'Contact NBV + approach feedback',
 'gg_region_feedback':'Region NBV + approach feedback',
 'gg_verify_feedback':'Contact verification + approach feedback',
 'vgn_region_feedback':'VGN + Region NBV + approach feedback',
 'gg_contact_nomap':'GraspGen Contact NBV | No grasp scene',
 'gg_region_nomap':'GraspGen Part NBV | No grasp scene',
 'gg_verify_nomap':'Contact verification NBV | No grasp scene',
 'vgn_region_nomap':'VGN Part NBV | No grasp scene',
 'gg_contact_support_nomap':'Contact NBV + table cost | Physics enabled',
 'gg_contact_support_best_nomap':'Contact NBV + stable table-aware ranking',
 'gg_contact_support_best_fast_nomap':'Baseline + faster computation',
 'gg_focus_support_best_fast_nomap':'Faster computation + focused score',
 'gg_fix_support_best_fast_nomap':'Table estimation and retry fix',
 'gg_observed_support_best_fast_feedback':'Table fix + visible obstacles + palm checks',
 'gg_obstacles_support_best_fast_feedback':'Known table + visible obstacle checks',
 'gg_path_support_best_fast_nomap':'Focused + sparse path information',
})


def main():
 parser=argparse.ArgumentParser();parser.add_argument('run',type=Path)
 parser.add_argument('--trials',type=int,nargs='+',required=True);args=parser.parse_args()
 base=args.run.resolve();out=base/'videos';out.mkdir(exist_ok=True)
 rows={r['global_trial']:r for r in json.loads((base/'analysis/records.json').read_text())}
 manifest=[];p.connect(p.DIRECT)
 try:
  for trial in args.trials:
   row=rows[trial];dest=out/f'trial_{trial:02d}.mp4'
   thumbs=replay_render.render(row,dest,base)
   sheet=Image.new('RGB',(960,720*len(thumbs)))
   for i,thumb in enumerate(thumbs):sheet.paste(thumb,(0,720*i))
   sheet.save(dest.with_suffix('.jpg'))
   manifest.append(dict(trial=trial,path=str(dest),sha256=replay_render.sha(dest),
     physical_success=row['physical_success'],task_success=primary_success(row),
     legacy_strict_part_success=row['task_success'],
     method=row['method'],playback='1x recorded simulation time',selection='Posthoc explanatory demo, not a success-rate estimate'))
   print(dest,flush=True)
 finally:p.disconnect()
 (out/'manifest.json').write_text(json.dumps(manifest,indent=2)+'\n')


if __name__=='__main__':main()
