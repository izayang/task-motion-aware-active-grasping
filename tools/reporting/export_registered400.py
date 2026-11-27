"""Export the completed 2026-11-26 analysis; never rerun or select simulations.

Requires the original local study directory, including its completed analysis.
The portable JSON export preserves all 1600 outcomes but omits frame trajectories.
"""
import argparse
import hashlib
import json
from pathlib import Path
import shutil
import statistics


ROOT = Path(__file__).resolve().parents[2]
METHODS = ['geometry', 'region', 'focused', 'coupled']
NAMES = dict(geometry='几何 NBV', region='任务区域 NBV',
             focused='针对性评分（不耦合）', coupled='原耦合评分')
CASE_FIELDS = '''case_id method object_id part_task part_label band obstacle_count
obstacle_layout case_origin physical_success official_result failure_reason accepted
search_time_s grasp_time_s total_time_s observation_camera_m observation_joint_rad
execution_joint_rad total_joint_rad stages_reached stage_motion view_commands
integrated_frames physical_audit physics_sha256 initial_coverage final_coverage
coverage_gain coverage_at_m maximum_depth_pose_alignment_s'''.split()


def read(path):
    return json.loads(path.read_text())


def sha(path):
    digest = hashlib.sha256()
    with path.open('rb') as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b''):
            digest.update(chunk)
    return digest.hexdigest()


def write(path, data):
    path.write_text(json.dumps(data, ensure_ascii=False, indent=2) + '\n')


def table(headers, rows):
    return '\n'.join(['| ' + ' | '.join(headers) + ' |',
                      '| ' + ' | '.join(['---'] * len(headers)) + ' |'] +
                     ['| ' + ' | '.join(map(str, row)) + ' |' for row in rows])


def report(summaries, pairs, funnel):
    text = ['# 同一400场景 × 四种评分：新后端实验',
            '1600次全部完成；每组400次，全部保留。视角源码为 `da3dd2d`，四组使用同一登记的新后端。当前发布默认是 **focused 针对性信息评分，不启用观察执行耦合**。这不是旧 `a6c841d` 整套冻结系统，也不包含后来统一耦合的150次开发试验。',
            '## 指标口径',
            '- 主成功是物理抓起；碰遮挡物本身不扣成功。在线部位约束启用，但这些数字不是额外独立认证的部位接触成功率。\n'
            '- 时间为各方法自己成功任务的 `search_time + grasp_time`，不含重置与失败耗时。运动量同样以各自成功任务为样本；共同成功配对另报。\n'
            '- 相机移动为观察阶段实际路程；关节运动为七关节相邻配置差的L2范数累加，单位rad，不是能耗。\n'
            '- 进入执行指实际出现执行事件，不是仅生成候选。进入执行用时包含感知、观察及动作检查，已经包含在总时间内。',
            '## 成功、时间与运动']
    rows = []
    for method in METHODS:
        s = summaries[method]
        lo, hi = s['success_wilson95']
        rows.append([NAMES[method], f"{s['pickups']}/400（{100*s['success_rate']:.2f}%）",
                     f'{100*lo:.2f}–{100*hi:.2f}%',
                     f"{s['successful_time_s']['mean']:.2f}",
                     f"{s['successful_time_s']['median']:.2f}",
                     f"{s['successful_time_s']['p90']:.2f}",
                     f"{s['successful_observation_m']['mean']:.3f}",
                     f"{s['successful_total_joint_rad']['mean']:.3f}"])
    text += [table(['方法', '抓起/400', '95% Wilson区间', '均时/s', '中位/s', 'P90/s',
                    '观察相机/m', '总关节/rad'], rows)]
    text += [table(['方法', '成功任务搜索/s', '成功任务抓取/s', '观察关节/rad', '执行关节/rad'],
                   [[NAMES[m]] + [f"{summaries[m][key]['mean']:.3f}" for key in
                     ['successful_search_time_s', 'successful_grasp_time_s',
                      'successful_observation_joint_rad', 'successful_execution_joint_rad']]
                    for m in METHODS])]
    text += ['## 进入执行与执行后损失',
             table(['方法', '进入执行', '进入前失败', '进入后失败', '进入后抓起率', '进入执行均时/s'],
                   [[NAMES[m], funnel[m]['entered_execution'], funnel[m]['failures_before_execution'],
                     funnel[m]['failures_after_execution_entry'],
                     f"{100*funnel[m]['physical_success_given_execution']:.2f}%",
                     f"{summaries[m]['first_accepted_search_time_s']['mean']:.2f}"] for m in METHODS]),
             '最后一列以该组全部进入执行的任务为样本，包括随后抓取失败者。',
             table(['方法', '10s内进入/400', '15s内进入/400', '20s内进入/400', '20s内抓起/400',
                    '30s内抓起/400', '≤0.75m且抓起/400', '一次视角命令且抓起/400'],
                   [[NAMES[m]] + [summaries[m]['entered_execution_within_time_s'][str(t)] for t in [10, 15, 20]] +
                    [summaries[m]['success_within_time_s'][str(t)] for t in [20, 30]] +
                    [summaries[m]['success_within_observation_m']['0.75'], summaries[m]['successful_one_view_command']]
                    for m in METHODS]),
             '这些是实测轨迹的事后累计计数，没有另设时间或路程截断实验。一次视角命令仍可能沿途连续观测。',
             '![时间、观察路程与进入执行累计曲线](efficiency_curves.png)',
             '## 同场景配对']
    rows = []
    for key in ['geometry__focused', 'region__focused', 'focused__coupled']:
        first, second = key.split('__')
        p = pairs[key]
        lo, hi = p['success_paired_bootstrap95']
        d = p['common_success_total_time_s_difference']
        rows.append([NAMES[first] + ' − ' + NAMES[second],
                     f"{p['first_only_success']} / {p['second_only_success']}",
                     f"{100*p['success_difference']:+.2f} [{100*lo:+.2f}, {100*hi:+.2f}]",
                     p['both_successes'],
                     f"{p['first_common_success_time_s']['mean']:.3f} / {p['second_common_success_time_s']['mean']:.3f}",
                     f"{d['mean']:+.3f} [{d['paired_bootstrap95'][0]:+.3f}, {d['paired_bootstrap95'][1]:+.3f}]"])
    text += [table(['比较（前−后）', '仅前成功/仅后成功', '成功率差/百分点 [95%]', '共同成功数',
                    '共同成功均时前/后/s', '配对时间差/s [95%]'], rows),
             '针对性评分比几何、区域、耦合分别多抓起18、24、20例。几何对照的共同成功样本中，针对性评分平均快0.386秒；其余两项时间差的95%配对区间包含0，不能据此断言速度提升。配对区间为按场景重采样的bootstrap；全部六组配对、运动差及双侧精确McNemar检验见 [paired.json](paired.json)。这些是未校正多重比较的探索性结果。']
    for key, title in [('object_id', '按物体'), ('part_label', '按指定部位'),
                       ('band', '按整物体遮挡程度'), ('obstacle_count', '按遮挡物数量')]:
        groups = summaries['focused']['subgroups'][key]
        rows = []
        for name in groups:
            rows.append([name, groups[name]['n']] +
                        [f"{summaries[m]['subgroups'][key][name]['pickups']} / "
                         f"{summaries[m]['subgroups'][key][name]['successful_time_s']['mean']:.2f}" for m in METHODS])
        text += ['## ' + title, '单元格为“抓起数 / 本组成功均时（秒）”。',
                 table(['分组', '每方法样本数'] + [NAMES[m] for m in METHODS], rows)]
    text += ['## 失败明细',
             table(['直接停止/执行结果'] + [NAMES[m] for m in METHODS],
                   [[reason] + [summaries[m]['failures'].get(reason, 0) for m in METHODS]
                    for reason in sorted({r for s in summaries.values() for r in s['failures']})]),
             '失败代码描述记录到的结果，不能直接当成根因。全部失败案例及物理核验指标见 [failures.json](failures.json)，所有1600条见 [cases.json](cases.json)。',
             '## 信息覆盖与障碍接触',
             table(['方法', '初始覆盖率', '最终覆盖率', '0.25m覆盖率', '0.5m覆盖率', '新增覆盖率/米'],
                   [[NAMES[m], f"{100*summaries[m]['coverage']['initial_coverage']['mean']:.2f}%",
                     f"{100*summaries[m]['coverage']['final_coverage']['mean']:.2f}%",
                     f"{100*summaries[m]['coverage_at_m']['0.25']['mean']:.2f}%",
                     f"{100*summaries[m]['coverage_at_m']['0.5']['mean']:.2f}%",
                     f"{summaries[m]['pooled_new_coverage_per_m']:.3f}"] for m in METHODS]),
             '覆盖率以全部400次为样本，为完整指定部位表面面积加权的离线估计。完整几何仅用于评价分母，不输入策略；提前停止后保留停止时覆盖率。新增覆盖率/米为累计新增覆盖率除以累计观察路程。覆盖计算错误为0。',
             table(['方法', '观察接触/400', '预抓取接触/到达该阶段', '接近接触/到达该阶段', '有障碍接触且抓起'],
                   [[NAMES[m], summaries[m]['stage_contacts']['observation']['contact_episodes']] +
                    [f"{summaries[m]['stage_contacts'][stage]['contact_episodes']}/{summaries[m]['stage_contacts'][stage]['reached_episodes']}"
                     for stage in ['pregrasp', 'approach']] +
                    [summaries[m]['obstacle_contact_and_pickup']['contact_success']] for m in METHODS]),
             '接触单独统计，不从物理抓起数扣除；各阶段事件可以发生在同一任务中，不能相加当作任务数。更多接触力、物体扰动及各阶段运动量见 [summary.json](summary.json)。',
             '## 数据、版本与解释边界',
             '- [400场景benchmark及复跑](../../benchmarks/occlusion/README.md)：轻/中/重133/133/134，20–40%/40–60%/60–80%；五物体各80、十部位各40；2/3遮挡物各200。保留原100例和新增300例，原顺序、种子、资产及标注均不变。\n'
             '- [执行顺序](case_order.json) · [登记来源与哈希](provenance.json) · [运行校验](validation.json) · [发布参数核对](release_validation.json) · [执行漏斗](execution_funnel.json)。原始日志、轨迹与source zip保留在本机study目录；这里导出全部案例的指标，不是原始帧记录的替代品。\n'
             '- 前三组是共享后端的信息评分对照；耦合组还包含已发布的合格参考抓法优先规则，四组不能统称单公式消融。与旧1600次的差异属于后端系统比较。\n'
             '- 400例扩大的是场景样本量；同场景未重复多轮，异步仿真与规划仍有波动。已使用的物体和场景不是独立留出泛化验证。',
             '针对性评分的优势同时体现在更多任务进入执行（352）和较少的执行后损失（31）；重遮挡、三个遮挡物及部分细小任务区域的收益更明显。更高的单位观察路程覆盖收益与这一结果一致，但这些统计不能单独证明某个评分项的因果贡献。']
    return '\n\n'.join(text) + '\n'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--study', type=Path, default=ROOT/'outputs/github_views_new_backend400_20261126')
    parser.add_argument('--output', type=Path, default=ROOT/'results/github_views_new_backend400_20261126')
    args = parser.parse_args()
    study, out = args.study.resolve(), args.output.resolve()
    assert out != study/'results', 'Keep the original analysis unchanged'
    status = read(study/'batch_status.json')
    assert status['completed_trials'] == 1600 and status['analysis_complete']
    data = study/'results'
    summaries, cases = read(data/'summary.json'), read(data/'cases.json')
    pairs, funnel = read(data/'paired.json'), read(data/'execution_funnel.json')
    validation = read(data/'validation.json')
    fixture = read(ROOT/'benchmarks/occlusion/multi400.json')
    order = read(study/'case_order.json')
    assert order == [r['case_id'] for r in fixture['trials']]
    out.mkdir(parents=True, exist_ok=True)
    files = ['summary.json', 'paired.json', 'validation.json', 'execution_funnel.json',
             'coverage_errors.json', 'index.html', 'efficiency_curves.png']
    for name in files:
        shutil.copy2(data/name, out/name)
    for method in METHODS:
        rows = cases[method]
        assert len(rows) == 400 and {r['case_id'] for r in rows} == set(order)
        successes = [r for r in rows if r['physical_success']]
        assert len(successes) == summaries[method]['pickups']
        assert abs(statistics.mean(r['total_time_s'] for r in successes) -
                   summaries[method]['successful_time_s']['mean']) < 1e-9
        assert sha(study/method/'trial_records.json') == validation[method]['records_sha256']
        assert sha(study/method/'protocol.json') == validation[method]['protocol_sha256']
        cases[method] = [{k: r[k] for k in CASE_FIELDS} for r in rows]
    write(out/'cases.json', cases)
    write(out/'failures.json', {m: [r for r in cases[m] if not r['physical_success']] for m in METHODS})
    write(out/'case_order.json', order)
    installation = read(study/'backend_installation.json')
    fair = read(study/'fairness.json')
    provenance = dict(schema_version=1, study='github_views_new_backend400_20261126',
        base_view_commit=installation['head'], default_policy='focused', completed_trials=1600,
        backend_file_sha256=installation['changed'], unchanged_view_files=installation['unchanged_view_files'],
        tested_runtime_source_sha256=fair['source_sha256'],
        fixture_sha256=sha(ROOT/'benchmarks/occlusion/multi400.json'),
        case_order_sha256=sha(study/'case_order.json'),
        original_analysis_sha256={name: sha(data/name) for name in files + ['cases.json', 'failures.json']},
        original_source_restoration=read(study/'source_restoration.json'),
        release_note='Historical restoration above happened after the test; this release intentionally reinstalls its registered backend.',
        raw_records_available_locally=True, exported_case_fields=CASE_FIELDS,
        source_archives_sha256={m: sha(study/m/'registered_source.zip') for m in METHODS},
        runtime_parameters={m: {k: v for k, v in read(study/m/'experiment_plan.json')['trials'][0].items()
                               if k in read(ROOT/'cfg/contact_regions/approach_repair.json')['runtime_overrides']}
                            for m in METHODS})
    write(out/'provenance.json', provenance)
    (out/'README.md').write_text(report(summaries, pairs, funnel))
    print('Exported all 1600 cases, all failures and verified original summaries to', out)


if __name__ == '__main__':
    main()
