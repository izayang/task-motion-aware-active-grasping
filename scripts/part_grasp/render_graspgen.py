"""Render actual recorded arm execution; never animate predicted success."""
import argparse,json
from pathlib import Path
import imageio.v2 as imageio
import pybullet as p
from PIL import Image
import render as replay_render
from contact_success import primary_success

replay_render.METHODS.update({
 'execution_baseline':'现有可见障碍检查＋首个可行抓法',
 'execution_recovery':'失败后开放稳定备选＋减少重复尝试',
 'execution_duration':'同一候选池＋预计动作时间选择',
 'vgn_region':'VGN＋部位区域 NBV',
 'gg_diffusion_region':'GraspGen 普通采样＋部位区域 NBV',
 'gg_part_region':'GraspGen 部位引导采样＋部位区域 NBV',
 'gg_part_contact':'GraspGen 部位引导采样＋接触信息 NBV',
 'gg_part_geometry':'GraspGen 部位引导采样＋几何 NBV',
 'gg_region_retry':'部位区域 NBV＋候选规划回退',
 'gg_contact_retry':'接触信息 NBV＋候选规划回退',
 'gg_verify_retry':'推测接触再验证 NBV＋候选规划回退',
 'gg_contact_complete':'接触 NBV＋完整接近＋候选回退',
 'gg_region_complete':'部位区域 NBV＋完整接近＋候选回退',
 'gg_verify_complete':'推测接触再验证＋完整接近＋候选回退',
 'gg_contact_feedback':'接触 NBV＋完整接近规划反馈',
 'gg_region_feedback':'部位区域 NBV＋相同规划反馈',
 'gg_verify_feedback':'推测接触再验证＋相同规划反馈',
 'vgn_region_feedback':'VGN＋部位区域 NBV＋相同规划反馈',
 'gg_contact_nomap':'GraspGen 接触 NBV｜抓取规划不加环境地图',
 'gg_region_nomap':'GraspGen 部位 NBV｜抓取规划不加环境地图',
 'gg_verify_nomap':'接触假设验证 NBV｜抓取规划不加环境地图',
 'vgn_region_nomap':'VGN 部位 NBV｜抓取规划不加环境地图',
 'gg_contact_support_nomap':'接触 NBV＋桌面软代价｜物理碰撞保留',
 'gg_contact_support_best_nomap':'接触 NBV＋桌面代价＋一致稳定选择',
 'gg_contact_support_best_fast_nomap':'当前基准＋计算提速',
 'gg_focus_support_best_fast_nomap':'计算提速＋针对性视角评分',
 'gg_fix_support_best_fast_nomap':'只修桌面估计与重试',
 'gg_observed_support_best_fast_feedback':'桌面修复＋可见障碍避让＋手掌接近检查',
 'gg_obstacles_support_best_fast_feedback':'共享已知桌面＋仅可见遮挡物路径检查',
 'gg_path_support_best_fast_nomap':'针对性视角评分＋少量沿途信息',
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
