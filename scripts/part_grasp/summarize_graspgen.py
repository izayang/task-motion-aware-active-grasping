"""Paired outcomes and timing, without treating early failures as speed wins."""
import argparse,json,itertools
from pathlib import Path
from collections import Counter
import numpy as np
from analyze_graspgen import NAMES
from contact_success import primary_success, describe


def main():
    parser=argparse.ArgumentParser();parser.add_argument('run',type=Path);a=parser.parse_args()
    base=a.run.resolve();out=base/'analysis';rows=json.loads((out/'records.json').read_text())
    methods=list(dict.fromkeys(r['method'] for r in rows));statistics={};pairs=[]
    key=lambda r:(r['scene_id'],r['part_task'],r.get('repeat',1))
    avg=lambda xs:float(np.mean(xs)) if xs else None
    for m in methods:
        group=[r for r in rows if r['method']==m];ok=[r for r in group if primary_success(r)]
        statistics[m]=dict(n=len(group),successes=len(ok),pickups=sum(r['physical_success'] for r in group),
            mean_all_s=avg([r['total_task_s'] for r in group]),
            mean_success_s=avg([r['total_task_s'] for r in ok]),
            mean_success_frames=avg([r['vgn_calls'] for r in ok]),
            mean_frames=avg([r['vgn_calls'] for r in group]),
            non_target_contact_trials=sum(r['audit']['robot_other_object_contact_steps']>0 for r in group),
            support_contact_trials=sum(r['audit']['robot_support_contact_steps']>0 for r in group),
            candidate_attempts=sum(len(r['executor'].get('candidate_attempts',[])) for r in group),
            by_task={task:dict(n=len(rs:=[r for r in group if (r['object_name']+'/'+r['part_task_name'])==task]),
                              successes=sum(primary_success(r) for r in rs),
                              pickups=sum(r['physical_success'] for r in rs))
                     for task in dict.fromkeys(r['object_name']+'/'+r['part_task_name'] for r in group)})
    for left,right in itertools.combinations(methods,2):
        x={key(r):r for r in rows if r['method']==left};y={key(r):r for r in rows if r['method']==right}
        common=sorted(x.keys()&y.keys());both=[k for k in common if primary_success(x[k]) and primary_success(y[k])]
        # All methods must reset to the same actual joint and object states.
        qdiff=[];odiff=[]
        for k in common:
            qdiff.append(np.max(abs(np.asarray(x[k]['audit']['initial_q'])-y[k]['audit']['initial_q'])))
            for ox,oy in zip(x[k]['audit']['initial_objects'],y[k]['audit']['initial_objects']):
                odiff.append(np.max(abs(np.r_[ox['pose'][0],ox['pose'][1]]-np.r_[oy['pose'][0],oy['pose'][1]])))
        pairs.append(dict(left=left,right=right,matched=len(common),both_success=len(both),
            left_only=sum(primary_success(x[k]) and not primary_success(y[k]) for k in common),
            right_only=sum(primary_success(y[k]) and not primary_success(x[k]) for k in common),
            mean_right_minus_left_on_joint_success_s=avg([y[k]['total_task_s']-x[k]['total_task_s'] for k in both]),
            maximum_initial_joint_difference=max(qdiff,default=None),
            maximum_initial_object_pose_component_difference=max(odiff,default=None)))
    (out/'paired_statistics.json').write_text(json.dumps(dict(methods=statistics,pairs=pairs),ensure_ascii=False,indent=2)+'\n')
    fmt=lambda x:'—' if x is None else f'{x:.2f}'
    metric_path=base/'evaluation_protocol.json'
    metric_text=describe(json.loads(metric_path.read_text())) if metric_path.exists() else '历史批次沿用 3 mm 全接触指标。'
    lines=['# 配对统计与失败审计','',metric_text,'',
        '下表的总耗时有两个口径。全部尝试均值会受到“失败后提前结束”的影响，不能直接解释为完成任务更快；成功耗时只用于描述成功子集。配对同时成功的时间差另列。','',
        '| 方法 | 部位任务成功 | 抓起 | 全部尝试平均秒 | 成功尝试平均秒 | 平均融合帧 |',
        '|---|---:|---:|---:|---:|---:|']
    for m,s in statistics.items():lines.append(f"| {NAMES[m]} | {s['successes']}/{s['n']} | {s['pickups']}/{s['n']} | {fmt(s['mean_all_s'])} | {fmt(s['mean_success_s'])} | {fmt(s['mean_frames'])} |")
    lines+=['','## 分任务','','| 方法 | 任务 | 本批部位成功 | 抓起 |','|---|---|---:|---:|']
    for m,s in statistics.items():
        for t,n in s['by_task'].items():lines.append(f"| {NAMES[m]} | {t} | {n['successes']}/{n['n']} | {n['pickups']}/{n['n']} |")
    lines+=['','## 配对成功与耗时','','右减左为负才表示右方更快；同时成功的配对数很少时不能据此作稳定加速结论。',
        '', '| 左 | 右 | 配对数 | 仅左成功 | 仅右成功 | 均成功 | 均成功时右减左秒 |',
        '|---|---|---:|---:|---:|---:|---:|']
    for s in pairs:lines.append(f"| {NAMES[s['left']]} | {NAMES[s['right']]} | {s['matched']} | {s['left_only']} | {s['right_only']} | {s['both_success']} | {fmt(s['mean_right_minus_left_on_joint_success_s'])} |")
    lines+=['','## 接触记录','','采用用户要求的宽松抓取设置，未声称避障改进。下面是发生过接触的试验数，不是碰撞次数；接触阶段和持续帧见逐帧物理日志。',
        '', '| 方法 | 非目标物体接触试验 | 桌面接触试验 |','|---|---:|---:|']
    for m,s in statistics.items():lines.append(f"| {NAMES[m]} | {s['non_target_contact_trials']}/{s['n']} | {s['support_contact_trials']}/{s['n']} |")
    lines+=['','## 可解释范围','',
        '- 同一物体朝向和重复编号配对。实际初始关节与物体姿态差值记录于 paired_statistics.json，不只比较配置文件名。',
        '- 观测帧数不是不同观察角度数；沿相机轨迹持续融合。视角决策数在 report.md。',
        '- 已有预标注模型只用于渲染当前可见标签；隐藏目标几何只参与执行后的接触审计。',
        '- 原版 ActiveGrasp 未修改。这些 VGN/GraspGen 行都是当前指定部位开发系统内的对照，不是声称重新测试了原版完整系统。',
        '- 两个固定物体、两个朝向仍是开发集，重复不能替代新物体和新遮挡布局测试。','']
    (out/'paired_report.md').write_text('\n'.join(lines))
    print(json.dumps(statistics,ensure_ascii=False,indent=2))


if __name__=='__main__':main()
