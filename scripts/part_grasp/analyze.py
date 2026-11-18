"""Offline actual-contact part success, separated from physical pickup."""
import argparse,hashlib,json,sys
from collections import Counter,defaultdict
from pathlib import Path
import numpy as np

REPO=Path(__file__).resolve().parents[2];ROOT=REPO
sys.path.insert(0,str(REPO/'scripts/contact_smoke'))
from analyze import audit_contacts


def main():
    p=argparse.ArgumentParser();p.add_argument('run',type=Path);a=p.parse_args()
    base=a.run.resolve();out=base/'analysis';out.mkdir(exist_ok=True)
    rows=json.loads((base/'trial_records.json').read_text())
    meta=json.loads((base/'state_recordings.json').read_text())
    results=[]
    for row,record in zip(rows,meta):
        physical=[json.loads(l) for l in (base/record['physics_file']).read_text().splitlines()]
        contact=audit_contacts(row,physical)
        success=bool(contact['tasks'][row['part_task']]['posthoc_compatible_success'] and row.get('legacy_direction_success',row['task_success']))
        trace=json.loads((base/f"part_trace_{row['global_trial']:02d}.json").read_text())
        item=dict(row)
        item.update(task_success=success,contact_audit=contact,
            source_state_file=str(base/record['state_file']),physics_file=str(base/record['physics_file']),
            total_task_s=sum(row['official'].get(k,0) for k in ('search_time','grasp_time')),
            semantic_first=trace[0],semantic_last=trace[-1],
            max_visible_allowed_pixels=max(t['visible_allowed_pixels'] for t in trace),
            first_stable_frame=next((t['frame'] for t in row['observation_trace'] if t.get('stable_candidates',0)>0),None),
            final_grasp_result=row['official']['result'],
            max_candidates=max(t['candidate_count'] for t in row['observation_trace']),
            max_stable_candidates=max(t.get('stable_candidates',0) for t in row['observation_trace']))
        item['state_sha256']=hashlib.sha256(Path(item['source_state_file']).read_bytes()).hexdigest()
        if success:reason='抓起且实际两指接触符合部位要求'
        elif row['physical_success']:reason='抓起，但接触了其他部位或接触标签未确定'
        elif not row['validation_trace']:reason='未找到稳定且部位合规的候选'
        else:reason='已进入抓取，未稳定抬起：'+row['official']['result']
        item['failure_reason']=reason;results.append(item)
        print(row['global_trial'],row['part_task_name'],row['occlusion'],row['method'],
            'pickup',row['physical_success'],'part-task',success,contact['finger_parts'],flush=True)
    (out/'records.json').write_text(json.dumps(results,ensure_ascii=False,indent=2)+'\n')
    summary={}
    for method in sorted(set(r['method'] for r in results)):
        rs=[r for r in results if r['method']==method]
        summary[method]=dict(trials=len(rs),physical_successes=sum(r['physical_success'] for r in rs),
            task_successes=sum(r['task_success'] for r in rs),
            mean_total_time_s=float(np.mean([r['total_task_s'] for r in rs])),
            mean_frames=float(np.mean([r['vgn_calls'] for r in rs])))
    (out/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
    lines=['# 指定部位主动抓取：闭环诊断','',
        '方向默认不限。所有方法共享可见标签输入、累积地图、部位筛选、抓取后端与原版抓取执行流程；只比较视角信息评分。此文件中的 task_success 来自执行后真实接触核验，不是共享运行器历史日志中的仅方向成功字段。','',
        '部位输入属于理想可见标注：仿真器为当前 RGB-D 能看到的目标表面提供标签。在线策略没有完整模型、隐藏标签或物体真值位姿；相机位姿来自机器人。过去观察信息保留。','',
        '| 方法 | 实际抓起 | 指定部位任务成功 | 平均搜索＋执行时间 | 平均融合帧数 |','|---|---:|---:|---:|---:|']
    names={'part_geometry':'部位筛选＋普通几何 NBV','part_nbv':'部位筛选＋部位加权 NBV'}
    for method,s in summary.items():lines.append(f"| {names[method]} | {s['physical_successes']}/{s['trials']} | {s['task_successes']}/{s['trials']} | {s['mean_total_time_s']:.1f} s | {s['mean_frames']:.1f} |")
    lines+=['','## 逐次结果','','| 编号 | 场景 | 指令 | 方法 | 实际抓起 / 部位成功 | 帧数 | 耗时 | 起始可见指定部位像素 | 结果 |','|---:|---|---|---|---|---:|---:|---:|---|']
    for r in results:
        lines.append(f"| {r['global_trial']} | {r['scene_id']} | {r['part_task_name']} | {names[r['method']]} | {r['physical_success']} / {r['task_success']} | {r['vgn_calls']} | {r['total_task_s']:.1f}s | {r['semantic_first']['visible_allowed_pixels']} | {r['failure_reason']} |")
    lines+=['','## 核验与限制','',
        '- 成功要求物体抬高超过 2 cm、最终两指接触且连续保持至少 0.5 秒；另外，最终 0.5 秒全部显著手指接触点必须落在指定允许区域并集。',
        '- 物理接触点到原视觉网格超过 3 mm 时记为未确定，不强行算部位成功。碰撞网格采用 VHACD，与视觉表面存在近似误差。',
        '- 在线接触预测是 VGN 姿态和宽度对应的双指接触近似，不是执行后接触保证。',
        '- self 表示没有额外遮挡物，仍有物体自身遮挡；external 表示加入固定外部挡块。实际初始部位可见度需看 visibility.json，不能仅凭场景名称宣称遮挡程度。',
        '- 80 帧是上限，不要求先看满；获得稳定、部位合规候选后即可执行。帧数不等于独立相机位置数。',
        '- 不增加抓取碰撞门槛；物理碰撞开启，碰桌/碰挡块记录仍保留在原始 audit 中。',
        '- 少量固定场景用于开发诊断，不能声称部位加权 NBV 已普遍优于几何 NBV。','']
    (out/'report.md').write_text('\n'.join(lines))


if __name__=='__main__':main()
