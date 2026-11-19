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

NAMES={'restored':'恢复版＋已知桌面','hand_sweep':'再加夹爪接近评分','full_motion':'再加整臂路径评分',
       'motion_repair':'整臂评分＋有限替代动作','table_proposals':'夹爪评分＋桌面感知候选',
       'combined_proposals_motion':'候选修正＋整臂评分',
       'combined_surface_preference':'组合＋表面接触优先评分',
       'directions':'任务主动观察＋保留不同方向候选',
       'contact_refinement':'任务主动观察＋接触姿态修正',
       'conditional_candidates':'首选受阻后补充／重排稳定抓法'}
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
                replay.METHODS[view['method']]=NAMES[r['ablation_arm']]+'｜有预扰动，不计合格任务'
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
    cards=''.join(f'<article><h2>#{m["trial"]} {html.escape(m["object"])} · {html.escape(m["task"])} · {NAMES[m["arm"]]}</h2><p>抓起：{"成功" if m["physical_success"] else "失败"}；部位核验：{"通过" if m["primary_part_success"] else "未通过"}；总耗时 {m["task_wall_s"]:.2f} 秒。{"发生明确预扰动，不计合格任务。" if m["excluded_due_to_preclosure_disturbance"] else ""}</p><video controls preload="metadata" poster="trial_{m["trial"]:02d}.jpg" src="trial_{m["trial"]:02d}.mp4"></video></article>' for m in manifest)
    page='''<!doctype html><html lang="zh"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1"><title>接近与闭合失败排查</title><style>body{max-width:1500px;margin:25px auto;padding:0 20px;font-family:system-ui;line-height:1.6;background:#edf1f6;color:#172439}main{display:grid;grid-template-columns:repeat(auto-fit,minmax(480px,1fr));gap:20px}article{background:white;border-radius:12px;padding:16px}h1{font-size:26px}h2{font-size:18px}video{width:100%;background:#101925}p{margin:8px 0}@media(max-width:550px){main{grid-template-columns:1fr}}</style><h1>接近与闭合失败排查 · 真实状态回放</h1><p>所有组共享静止初始化、已知桌面、任务主动观察和抓取网络。以下为解释性案例，包含改善与失败；总体结论使用完整注册批次。</p><p>按记录的物理步长 1× 回放；计算等待可能与墙钟时间不同。每段标题单独标出实际搜索＋执行耗时。绿色表示当时已观察的允许部位，不显示隐藏标签。</p><main>CARDS</main></html>'''
    (out/'index.html').write_text(page.replace('CARDS',cards))


if __name__=='__main__':main()
