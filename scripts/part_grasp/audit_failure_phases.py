"""Offline phase/contact evidence. Does not infer a cause from a planner code alone."""
import argparse,json
from pathlib import Path
from collections import defaultdict,Counter
from analyze_graspgen import NAMES


def main():
    parser=argparse.ArgumentParser();parser.add_argument('run',type=Path);a=parser.parse_args()
    base=a.run.resolve();rows=json.loads((base/'analysis/records.json').read_text());results=[]
    for row in rows:
        counts=Counter();phase_steps=defaultdict(set);link_steps=defaultdict(set)
        with Path(row['physics_file']).open() as f:
            for line in f:
                frame=json.loads(line)
                for c in frame['contacts']:
                    if c['body_a']==frame['robot_uid']:other,link=c['body_b'],c['link_a']
                    elif c['body_b']==frame['robot_uid']:other,link=c['body_a'],c['link_b']
                    else:continue
                    if other==frame['robot_uid']:kind='self'
                    elif other==frame['support_uid']:kind='table'
                    elif other==frame['target_uid']:kind='target_finger' if link in (9,10) else 'target_nonfinger'
                    else:kind='non_target'
                    phase_steps[(frame['phase'],kind)].add(frame['step'])
                    link_steps[(frame['phase'],kind,int(link))].add(frame['step'])
        evidence=[dict(phase=ph,kind=kind,link=link,contact_steps=len(steps))
                  for (ph,kind,link),steps in sorted(link_steps.items())]
        execution_contacts=[x for x in evidence if x['phase']=='grasp_execution' and x['kind'] in ('table','non_target')]
        movement_failed=row['official']['result'] in ('pregrasp_execution_failed','approach_execution_failed',
            'grasp_pose_not_reached','retreat_execution_failed')
        if movement_failed and execution_contacts:
            explanation='实际执行未完成；该阶段记录到 '+', '.join(
                ('桌面' if x['kind']=='table' else '非目标遮挡物')+f"—机器人 link {x['link']}" for x in execution_contacts)
        elif movement_failed:explanation='实际执行未完成，但本阶段没有环境接触记录；需继续排查控制/自碰撞'
        else:explanation=row['failure_reason']
        results.append(dict(trial=row['global_trial'],method=row['method'],scene=row['scene_id'],
            part_task=row['part_task'],task_success=row['task_success'],official_result=row['official']['result'],
            explanation=explanation,contacts_by_link_and_phase=evidence,
            observation_environment_contact=any(ph in ('observation','observation_motion','view_planning')
                 and kind in ('table','non_target') for ph,kind in phase_steps),
            grasp_environment_contact=bool(execution_contacts),
            failed_motion_with_environment_contact=bool(movement_failed and execution_contacts)))
    out=base/'analysis';(out/'phase_contact_audit.json').write_text(json.dumps(results,ensure_ascii=False,indent=2)+'\n')
    lines=['# 失败发生在哪一阶段，实际碰到了什么','',
        '只使用已经记录的物理接触解释失败。规划器未找到路径不等同于仿真中发生碰撞；执行失败同时出现环境接触则单独列出。阶段标签没有细分到每个控制周期的接近/闭合动作，避免进一步过度归因。',
        '', '机器人 link 8 是手掌，9/10 是手指，3–6 是臂段；接触帧只统计原记录中法向力大于 0.01 N 的接触。仿真接触力未做实物标定，本文不以力值作物理性能结论。',
        '', '| 方法 | 总试验 | 观察期间有环境接触 | 抓取执行期间有环境接触 | 动作失败且执行期间有环境接触 |',
        '|---|---:|---:|---:|---:|']
    for method in dict.fromkeys(r['method'] for r in results):
        rs=[r for r in results if r['method']==method]
        lines.append(f"| {NAMES[method]} | {len(rs)} | {sum(r['observation_environment_contact'] for r in rs)} | {sum(r['grasp_environment_contact'] for r in rs)} | {sum(r['failed_motion_with_environment_contact'] for r in rs)} |")
    lines+=['','## 逐次失败','','| 编号 | 方法 | 场景/部位 | 直接证据 |','|---:|---|---|---|']
    for r in results:
        if not r['task_success']:lines.append(f"| {r['trial']} | {NAMES[r['method']]} | {r['scene']}/{r['part_task']} | {r['explanation']} |")
    (out/'failure_phases.md').write_text('\n'.join(lines)+'\n')
    print('Audited',len(results),'trials')


if __name__=='__main__':main()
