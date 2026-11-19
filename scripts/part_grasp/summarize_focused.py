"""Frozen-metric, paired outcome/time report for the four efficiency arms."""
import argparse,hashlib,itertools,json
from collections import defaultdict
from pathlib import Path
import numpy as np
from audit_contact_tolerance import evaluate
from contact_success import ContactSuccessEvaluator, describe

REPO=Path(__file__).resolve().parents[2]
NAMES={
    'gg_contact_support_best_nomap':'当前基准',
    'gg_contact_support_best_fast_nomap':'仅计算提速',
    'gg_focus_support_best_fast_nomap':'计算提速＋针对性评分',
    'gg_path_support_best_fast_nomap':'针对性评分＋沿途信息'}


def mean(values):
    return float(np.mean(values)) if len(values) else None


def main():
    ap=argparse.ArgumentParser();ap.add_argument('run',type=Path);a=ap.parse_args();base=a.run.resolve()
    out=base/'analysis';rows=json.loads((out/'records.json').read_text())
    plan=json.loads((base/'experiment_plan.json').read_text())
    protocol=json.loads((base/'protocol.json').read_text())
    assert len(rows)==plan['planned_trials'], 'Do not report incomplete batch as final'
    metric=json.loads((base/'evaluation_protocol.json').read_text())
    assert hashlib.sha256((base/'evaluation_protocol.json').read_bytes()).hexdigest()==protocol['evaluation_protocol_sha256']
    # Registered source/config files must not have been edited during this batch.
    checked={}
    for name,digest in protocol['source_sha256'].items():
        path=REPO/name
        checked[name]=hashlib.sha256(path.read_bytes()).hexdigest()==digest
    assert all(checked.values()),[k for k,v in checked.items() if not v]
    shared_keys=['scene_id','config','object_id','part_task','allowed_parts','task',
        'backend','backend_seed','target_index','view_library','recovery','lazy_views',
        'event_recovery','stability_window','motion_objective','collision_profile',
        'grasp_execution_profile','author_candidate_limit','author_complete_approach',
        'author_planning_feedback','finger_contact_guard','support_cost_weight',
        'support_best_stable','author_grasp_map']
    conditions={}
    for row in rows:
        key=(row['scene_id'],row['part_task'],row['repeat'])
        contract={k:row[k] for k in shared_keys}
        if key in conditions:assert contract==conditions[key],key
        else:conditions[key]=contract
    labels={oid:np.load(REPO/'data/contact_regions/annotations'/f'{oid}.npz')['face_part_ids']
            for oid in {r['object_id'] for r in rows}}
    evaluator=ContactSuccessEvaluator(metric)
    for row in rows:
        ls=labels[row['object_id']]
        assert evaluate(row,ls,.003)==row['task_success']
        row['primary_contact_audit']=evaluator.audit(row)
        row['primary_part_success']=row['primary_contact_audit']['success']
        row['strict_5mm_success']=evaluate(row,ls,.005)
        row['majority_50_success']=evaluate(row,ls,.005,.5)
        row['majority_90_success']=evaluate(row,ls,.005,.9)
        forces=defaultdict(lambda:[0.,0.])
        for sample in row['contact_audit']['samples']:
            item=forces[(sample['step'],sample['finger'])];item[0]+=sample['force_n']
            if sample['surface_distance_m']<=.005 and int(ls[sample['source_face']]) in row['allowed_parts']:
                item[1]+=sample['force_n']
        row['legacy_5mm_target_force_fraction_min_by_finger']={str(f):min(
            (good/total for (step,finger),(total,good) in forces.items() if finger==f and total>0),default=0.)
            for f in (9,10)}
        row['target_force_fraction_min_by_finger']=row['primary_contact_audit']['target_force_fraction_min_by_finger']
        row['target_force_fraction_for_criterion_by_finger']=row['primary_contact_audit']['criterion_force_fraction_by_finger']
        trace=json.loads((base/f"backend_trace_{row['global_trial']:02d}.json").read_text())
        row['contact_timing_s']={k:sum(t.get(k,0.) for t in trace)
            for k in ['pad_evidence_s','finger_guard_s','candidate_pool_s','inference_s','wall_s']}
        row['extra_path_scoring_s']=sum(d.get('path_information',{}).get('additional_scoring_s',0.) for d in row['path_decisions'])
        row['path_choice_changes']=sum(d.get('path_information',{}).get('choice_changed',False) for d in row['path_decisions'])
    (out/'evaluation_records.json').write_text(json.dumps(rows,ensure_ascii=False,indent=2)+'\n')
    methods={};pairs=[]
    for name in NAMES:
        rs=[r for r in rows if r['method']==name]
        if not rs:continue
        ok=[r for r in rs if r['primary_part_success']]
        methods[name]=dict(n=len(rs),pickups=sum(r['physical_success'] for r in rs),
            primary_successes=len(ok),legacy_strict_successes=sum(r['task_success'] for r in rs),
            strict_5mm_successes=sum(r['strict_5mm_success'] for r in rs),
            force_50_successes=sum(r['majority_50_success'] for r in rs),
            force_90_successes=sum(r['majority_90_success'] for r in rs),
            mean_all_s=mean([r['total_task_s'] for r in rs]),
            mean_success_s=mean([r['total_task_s'] for r in ok]),
            mean_frames=mean([r['vgn_calls'] for r in rs]),
            mean_view_decisions=mean([r['view_decisions'] for r in rs]),
            mean_backend_s=mean([r['backend_total_s'] for r in rs]),
            mean_camera_planning_s=mean([r['profile_inclusive_s'].get('feedback_controller.py:plan_ranked_views',0.) for r in rs]),
            mean_camera_motion_phase_s=mean([r['profile_inclusive_s'].get('planned_camera.py:execute_observation_path',0.) for r in rs]),
            mean_grasp_execution_s=mean([r['official'].get('grasp_time',0.) for r in rs]),
            mean_contact_timing_s={k:mean([r['contact_timing_s'][k] for r in rs]) for k in rs[0]['contact_timing_s']},
            mean_endpoint_scoring_s=mean([r['profile_inclusive_s'].get('graspgen_policy.py:gains',0.) for r in rs]),
            mean_extra_path_scoring_s=mean([r['extra_path_scoring_s'] for r in rs]),
            path_choices_changed=sum(r['path_choice_changes'] for r in rs),
            deadlines={str(t):sum(r['primary_part_success'] and r['total_task_s']<=t for r in rs) for t in (20,30,45,60)},
            by_task={task:dict(n=len(sub:=[r for r in rs if r['object_id']+'/'+r['part_task']==task]),
                successes=sum(r['primary_part_success'] for r in sub),pickups=sum(r['physical_success'] for r in sub),
                mean_s=mean([r['total_task_s'] for r in sub])) for task in sorted({r['object_id']+'/'+r['part_task'] for r in rs})})
    key=lambda r:(r['scene_id'],r['part_task'],r['repeat'])
    for left,right in itertools.combinations(methods,2):
        x={key(r):r for r in rows if r['method']==left};y={key(r):r for r in rows if r['method']==right}
        common=sorted(x.keys()&y.keys());both=[k for k in common if x[k]['primary_part_success'] and y[k]['primary_part_success']]
        qdiff=[];odiff=[]
        for k in common:
            qdiff.append(float(np.max(abs(np.asarray(x[k]['audit']['initial_q'])-y[k]['audit']['initial_q']))))
            for ox,oy in zip(x[k]['audit']['initial_objects'],y[k]['audit']['initial_objects']):
                odiff.append(float(np.max(abs(np.r_[ox['pose'][0],ox['pose'][1]]-np.r_[oy['pose'][0],oy['pose'][1]]))))
        detail=[dict(key=k,left_trial=x[k]['global_trial'],right_trial=y[k]['global_trial'],
            left_s=x[k]['total_task_s'],right_s=y[k]['total_task_s'],
            delta_s=y[k]['total_task_s']-x[k]['total_task_s'],
            delta_frames=y[k]['vgn_calls']-x[k]['vgn_calls']) for k in both]
        pairs.append(dict(left=left,right=right,matched=len(common),both_success=len(both),
            left_only=sum(x[k]['primary_part_success'] and not y[k]['primary_part_success'] for k in common),
            right_only=sum(y[k]['primary_part_success'] and not x[k]['primary_part_success'] for k in common),
            mean_right_minus_left_s=mean([p['delta_s'] for p in detail]),
            median_right_minus_left_s=float(np.median([p['delta_s'] for p in detail])) if detail else None,
            mean_right_minus_left_frames=mean([p['delta_frames'] for p in detail]),
            max_initial_joint_difference=max(qdiff,default=None),max_initial_object_component_difference=max(odiff,default=None),
            joint_success_details=detail))
    summary=dict(metric=metric,methods=methods,pairs=pairs,registered_hashes_verified=len(checked),
        shared_configuration_keys_verified=shared_keys,matched_conditions=len(conditions),
        postprocessing_sha256={name:hashlib.sha256(Path(__file__).with_name(name).read_bytes()).hexdigest()
            for name in ('summarize_focused.py','audit_contact_tolerance.py','analyze_graspgen.py','contact_success.py')})
    (out/'optimization_summary.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2)+'\n')
    report(base,rows,summary)
    plot(out,summary)
    print(json.dumps(summary,ensure_ascii=False,indent=2))


def report(base,rows,s):
    fmt=lambda x:'—' if x is None else f'{x:.2f}'
    lines=['# 针对性视角评分与提速：同期四组闭环结果','',
        '每方法 16 次：两个开发物体，各两种部位任务、两个朝向、两次重复；存在外部遮挡，方向不限。方法顺序按条件随机。四次接口预跑不混入正式统计。','',
        describe(s['metric'])+' 本批所有组使用同一冻结规则；旧 3 mm 全接触指标单列。','',
        '| 方法 | 稳定拾取 | 主要部位成功 | 旧严格部位成功 | 全部尝试平均秒 | 平均融合帧 | 平均视角决策 |',
        '|---|---:|---:|---:|---:|---:|---:|']
    for m,v in s['methods'].items():lines.append(f"| {NAMES[m]} | {v['pickups']}/{v['n']} | {v['primary_successes']}/{v['n']} | {v['legacy_strict_successes']}/{v['n']} | {fmt(v['mean_all_s'])} | {fmt(v['mean_frames'])} | {fmt(v['mean_view_decisions'])} |")
    lines+=['','## 配对速度','',
        '仅比较双方都完成主要部位任务的配对；右减左小于零表示右方更快。该子集会受成功条件影响，必须同时看总体成功率和截止时间成功数。','',
        '| 左方法 | 右方法 | 仅左成功 | 仅右成功 | 共同成功 | 右减左均值秒 | 中位数秒 | 融合帧差 |',
        '|---|---|---:|---:|---:|---:|---:|---:|']
    for p in s['pairs']:lines.append(f"| {NAMES[p['left']]} | {NAMES[p['right']]} | {p['left_only']} | {p['right_only']} | {p['both_success']} | {fmt(p['mean_right_minus_left_s'])} | {fmt(p['median_right_minus_left_s'])} | {fmt(p['mean_right_minus_left_frames'])} |")
    lines+=['','## 给定时间内完成任务','', '| 方法 | 20 秒内 | 30 秒内 | 45 秒内 | 60 秒内 |','|---|---:|---:|---:|---:|']
    for m,v in s['methods'].items():lines.append('| '+NAMES[m]+' | '+' | '.join(f"{v['deadlines'][str(t)]}/{v['n']}" for t in (20,30,45,60))+' |')
    lines+=['','## 时间花在哪里','',
        '后端处理包含接触检查、候选池和 GPU worker；不能把父计时和子计时重复相加。运动与感知也重叠。','',
        '| 方法 | 后端累计秒/任务 | 指垫检查 | 完整手指检查 | 候选池维护 | 终点评分 | 额外沿途评分 |',
        '|---|---:|---:|---:|---:|---:|---:|']
    for m,v in s['methods'].items():
        c=v['mean_contact_timing_s']
        lines.append(f"| {NAMES[m]} | {fmt(v['mean_backend_s'])} | {fmt(c['pad_evidence_s'])} | {fmt(c['finger_guard_s'])} | {fmt(c['candidate_pool_s'])} | {fmt(v['mean_endpoint_scoring_s'])} | {fmt(v['mean_extra_path_scoring_s'])} |")
    lines+=['','| 方法 | 相机路径规划 | 相机运动阶段（含并行感知） | 抓取执行 |','|---|---:|---:|---:|']
    for m,v in s['methods'].items():
        lines.append(f"| {NAMES[m]} | {fmt(v['mean_camera_planning_s'])} | {fmt(v['mean_camera_motion_phase_s'])} | {fmt(v['mean_grasp_execution_s'])} |")
    lines+=['','## 评价口径敏感性','', '| 方法 | 旧 3 mm 全接触 | 旧 5 mm 全接触 | 旧 5 mm / 50% | 本批主指标 | 旧 5 mm / 90% |','|---|---:|---:|---:|---:|---:|']
    for m,v in s['methods'].items():lines.append('| '+NAMES[m]+' | '+' | '.join(str(v[k]) for k in ('legacy_strict_successes','strict_5mm_successes','force_50_successes','primary_successes','force_90_successes'))+' |')
    lines+=['','## 逐次结果','', '| 编号 | 方法 | 物体/部位/朝向 | 重复 | 抓起 | 主要部位 | 秒 | 融合帧 | 视角决策 | 停止原因 |','|---|---|---|---:|---|---|---:|---:|---:|---|']
    for r in rows:lines.append(f"| {r['global_trial']} | {NAMES[r['method']]} | {r['scene_id']}/{r['part_task']} | {r['repeat']} | {r['physical_success']} | {r['primary_part_success']} | {r['total_task_s']:.2f} | {r['vgn_calls']} | {r['view_decisions']} | {r['stop_reason']} |")
    phases_path=base/'analysis/phase_contact_audit.json'
    if phases_path.exists():
        phases={r['trial']:r for r in json.loads(phases_path.read_text())}
        lines+=['','## 按本轮主要部位指标解释失败','',
            '以下只列主指标未通过的案例。旧 failure_phases.md 的失败列表按 3 mm 全接触定义，不应混读。机器人 link 8 为手掌，9/10 为手指，其余列出的 link 5 为臂段。接触与执行失败同时出现是直接记录，不单凭它证明唯一因果。','',
            '| 试验 | 方法 | 直接证据 |','|---|---|---|']
        for r in rows:
            if r['primary_part_success']:continue
            if r['physical_success']:
                f=r.get('target_force_fraction_for_criterion_by_finger',r['target_force_fraction_min_by_finger'])
                reason=f"抓起成功；本批规则下两指目标部位接触力比例 {f['9']:.1%} / {f['10']:.1%}，未同时达到本批部位要求。"
                if r['majority_50_success']:reason+=' 按 50% 主接触定义可通过，属于任务口径敏感案例。'
            else:reason=phases[r['global_trial']]['explanation']
            lines.append(f"| {r['global_trial']} | {NAMES[r['method']]} | {reason} |")
    lines+=['','## 解释范围与复核','',
        '- 当前基准是同一次实验中运行的 GitHub 推荐算法设置，不是拿历史 15/16 和本轮结果直接拼接。',
        '- 四组共享动作检查、抓取网络、相机候选、稳定规则和 0.25 运动时间代价；原版 ActiveGrasp 没有修改，本轮不是原版完整系统对比。',
        '- 编译提速保持静态输入上的接触判定，但在线采样时刻会变化，因此闭环轨迹不保证逐位相同。',
        '- 源码及配置哈希逐项核验通过；初始关节和物体状态的配对差值见 optimization_summary.json。',
        '- 只用当前及历史可见部位标签和深度；完整物体几何仅参与仿真与离线接触核验。',
        '- 暂不声称避障提升：抓取规划沿用宽松地图设置，物理碰撞保留，环境接触另按阶段报告。',
        '- 两个固定物体和已有布局是开发集；16 次/方法不能替代未见物体和遮挡布局泛化测试，也未证明统计显著。',
        '- 观察帧数是持续融合帧，不是独立拍摄角度。没有强迫看满预算；符合现有稳定与动作检查即执行。',
        '- 图像/录像只用于解释个例，整体结果来自完整批次。','']
    (base/'analysis/optimization_report.md').write_text('\n'.join(lines))


def plot(out,s):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.font_manager import FontProperties
    font=FontProperties(fname='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')
    fig,ax=plt.subplots(figsize=(8,4.8))
    for m,v in s['methods'].items():
        ax.plot([20,30,45,60],[v['deadlines'][str(t)]/v['n'] for t in (20,30,45,60)],marker='o',label=NAMES[m])
    ax.set_ylim(0,1.05);ax.set_xlabel('任务总时间上限（秒）',fontproperties=font)
    ax.set_ylabel('上限内完成主要部位任务的比例',fontproperties=font)
    ax.set_title('同期四组比较；失败不算提速',fontproperties=font)
    ax.legend(prop=font,loc='lower right');ax.grid(alpha=.25)
    fig.tight_layout();fig.savefig(out/'deadline_success.png',dpi=160);plt.close(fig)


if __name__=='__main__':main()
