"""Read stored observations and physics to diagnose cross-object pickup failures."""
import hashlib
import json
from collections import Counter
from pathlib import Path
import sys
from types import ModuleType
import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT/'src'))
# Load the two math-only modules without starting the ROS package initializer.
package = ModuleType('active_grasp')
package.__path__ = [str(ROOT/'src/active_grasp')]
sys.modules['active_grasp'] = package
from active_grasp.graspgen_geometry import to_vgn_pose
from active_grasp.support_grasp_cost import SupportGraspCost


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main():
    source = ROOT/'outputs/catalog_coverage_20261118/combined/analysis/evaluation_records.json'
    all_rows = json.loads(source.read_text())
    active = {o['object_id'] for o in json.loads((ROOT/'data/contact_regions/catalog.json').read_text())['objects']}
    rows = [r for r in all_rows if r['object_id'] in active]
    phases = {p['trial']: p for p in json.loads((source.parent/'phase_contact_audit.json').read_text())}
    current = 'gg_focus_support_best_fast_nomap'
    details = []
    support = SupportGraspCost()
    for row in rows:
        block = ROOT/row['block_directory']
        backend_path = block/f"backend_trace_{row['block_trial']:02d}.json"
        trace = json.loads(backend_path.read_text())[-1]
        selected = next((c for c in row['validation_trace'][-1]['candidates'] if c['result'] == 'ready'), None)
        assert selected is not None
        raw = np.asarray(selected['pose'])
        track = min(trace['tracks'], key=lambda t: np.max(abs(to_vgn_pose(np.asarray(t['pose'])) - raw)))
        mismatch = float(np.max(abs(to_vgn_pose(np.asarray(track['pose'])) - raw)))
        assert mismatch < 1e-5, (row['global_trial'], mismatch)
        contacts = [c for c in phases[row['global_trial']]['contacts_by_link_and_phase']
                    if c['phase'] == 'grasp_execution' and c['kind'] in ('table', 'non_target')]
        audit = row['audit']; executor = row['executor']
        info = dict(trial=row['global_trial'], method=row['method'], object_id=row['object_id'],
            name=row['object_name'], task=row['part_task'], task_name=row['part_task_name'],
            physical_success=row['physical_success'], result=row['official']['result'],
            selected_quality=selected['quality'], selected_priority=track['priority'],
            support_estimate=trace['support_estimate'], selected_support_geometry=track.get('support_geometry'),
            full_approach_fraction=executor.get('approach_fraction'),
            full_retreat_fraction=executor.get('retreat_fraction'),
            position_error_mm=executor.get('hand_position_error_m', 0)*1000 if 'hand_position_error_m' in executor else None,
            rotation_error_deg=executor.get('hand_rotation_error_rad', 0)*180/np.pi if 'hand_rotation_error_rad' in executor else None,
            execution_environment_contacts=contacts, max_lift_mm=audit['max_lift_m']*1000,
            max_bilateral_hold_frames=audit['max_hold_steps'],
            backend_source=str(backend_path.relative_to(ROOT)), backend_sha256=sha(backend_path))
        if row['method'] == current and not row['physical_success']:
            physics_path = Path(row['physics_file'])
            frames = [json.loads(line) for line in physics_path.read_text().splitlines()]
            execution = [f for f in frames if f['phase'] == 'grasp_execution']
            first_close = next((f for f in execution if sum(f['joints'][9:11]) < .075), None)
            start_pose = frames[0]['objects'][0]
            first_contacts = {}; bilateral = 0
            for frame in execution:
                links = set()
                for c in frame['contacts']:
                    if c['body_a'] == frame['robot_uid'] and c['body_b'] == frame['target_uid']:
                        link = c['link_a']
                    elif c['body_b'] == frame['robot_uid'] and c['body_a'] == frame['target_uid']:
                        link = c['link_b']
                    else:
                        continue
                    links.add(link); first_contacts.setdefault(link, frame['step'])
                bilateral += {9, 10}.issubset(links)
            info['physics_evidence'] = dict(source=str(physics_path.relative_to(ROOT)), sha256=sha(physics_path),
                first_observed_closing_step=first_close['step'] if first_close else None,
                closing_detection_note='First measured aperture below 75 mm, not a logged command timestamp.',
                first_target_contact_step_by_robot_link=first_contacts,
                bilateral_contact_frames_during_execution=bilateral,
                end_execution_gripper_width_mm=sum(execution[-1]['joints'][9:11])*1000)
            if first_close:
                p = first_close['objects'][0]
                info['physics_evidence'].update(
                    object_displacement_at_first_closing_mm=float(np.linalg.norm(np.asarray(p[0])-start_pose[0])*1000),
                    object_rotation_at_first_closing_deg=float((Rotation.from_quat(p[1])*Rotation.from_quat(start_pose[1]).inv()).magnitude()*180/np.pi))
        if row['global_trial'] in (30, 32):
            obs_path = block/f"observations_{row['block_trial']:02d}.npz"
            with np.load(obs_path) as data:
                depth, labels, pose = data['depths'][0], data['labels'][0], data['poses'][0]
                fx, fy, cx, cy = data['intrinsic'][:4]
            yy, xx = np.mgrid[0:depth.shape[0]:3, 0:depth.shape[1]:3]
            z = depth[yy, xx]; keep = (labels[yy, xx] == 0) & np.isfinite(z) & (z > .02) & (z < .99)
            x,y,z=xx[keep],yy[keep],z[keep]
            points=np.c_[(x-cx)*z/fx,(y-cy)*z/fy,z]@pose[:3,:3].T+pose[:3,3]
            lo,hi=np.asarray(audit['bbox_min']),np.asarray(audit['bbox_max'])
            outside=(points[:,0]<lo[0])|(points[:,0]>hi[0])|(points[:,1]<lo[1])|(points[:,1]>hi[1])
            all_levels=points[outside,2]
            gated=all_levels[(all_levels>lo[2]-.08)&(all_levels<lo[2]+.06)]
            bins=np.floor(all_levels/.002).astype(int);unique,counts=np.unique(bins,return_counts=True)
            center=(unique[counts.argmax()]+.5)*.002
            selected_levels=all_levels[abs(all_levels-center)<.003]
            recovered_height=float(np.median(selected_levels))
            _,geometry=support.evaluate(np.asarray(track['pose']),recovered_height)
            info['offline_table_filter_diagnostic']=dict(
                source=str(obs_path.relative_to(ROOT)),sha256=sha(obs_path),
                original_z_window_m=[float(lo[2]-.08),float(lo[2]+.06)],
                original_gated_samples=len(gated),outside_non_target_depth_samples=len(all_levels),
                dominant_height_without_bbox_z_gate_m=recovered_height,
                dominant_height_samples=len(selected_levels),
                selected_grasp_geometry_using_recovered_height=geometry,
                note='Offline diagnostic on the same first depth image. No controller change, no new grasp outcome.')
        details.append(info)
    methods={}
    for method in dict.fromkeys(r['method'] for r in rows):
        rs=[r for r in details if r['method']==method]
        methods[method]=dict(n=len(rs),pickups=sum(r['physical_success'] for r in rs),
            objects={oid:dict(n=len(part:=[r for r in rs if r['object_id']==oid]),
                pickups=sum(r['physical_success'] for r in part),
                failed_results=dict(Counter(r['result'] for r in part if not r['physical_success'])),
                no_table_estimate=sum('height_m' not in r['support_estimate'] for r in part))
                for oid in dict.fromkeys(r['object_id'] for r in rs)})
    output=ROOT/'results/object_execution_diagnosis_20261118';output.mkdir(parents=True,exist_ok=True)
    result=dict(scope='Offline diagnosis of the existing 104 executions; no new trial or runtime fix.',
        source_records=str(source.relative_to(ROOT)),source_sha256=sha(source),methods=methods,records=details)
    (output/'diagnosis.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    current_rows=[r for r in details if r['method']==current]
    lines=['# 其他物体为何抓取成功率偏低', '',
        '分析当前针对性视角评分版本，保留五类物体；同批旧评分作参照。本报告统计真实稳定抓起，与毫米级部位核验无关。使用已有记录，未重新运行仿真。', '',
        '| 物体 | 当前抓起 | 旧评分抓起 | 当前失败发生在哪 |', '|---|---:|---:|---|']
    old='gg_contact_support_best_fast_nomap'
    names={'025_mug':'杯子','043_phillips_screwdriver':'螺丝刀','033_spatula':'锅铲','polyhaven_wooden_spoon':'木勺','006_mustard_bottle':'瓶子'}
    for oid,s in methods[current]['objects'].items():
        other=methods[old]['objects'][oid]
        lines.append(f"| {names[oid]} | {s['pickups']}/{s['n']} | {other['pickups']}/{other['n']} | {s['failed_results']} |")
    lines += ['', '## 直接原因与代码对应', '',
        '1. 这 52 次当前方法运行全部已有 ready 抓取候选，接近和撤离的规划路径比例均为 1。21 次实际抓起失败中，16 次停止在接近、到位检查或撤离，5 次执行到闭合／抬升但没有稳定夹住。排除杯子后，其他物体是 40 次中 21 次抓起、19 次失败（14 次动作未完成，5 次未夹稳）。', '',
        '2. 锅铲最突出：yaw 0° 的 6 次当前方法运行都没有有效桌面估计。estimate_support 用目标包围盒下缘限定桌面高度；该姿态的包围盒下缘过低，导致真正可见的桌面被滤掉。日志报告 0 个样本，SupportGraspCost 随后返回 0。GraspGenPolicy.integrate 又只在 support_info 为 None 时尝试估计，失败的字典也会阻止后续重试。', '',
        '3. 即使估计到桌面，软代价只影响排序，不保证选出无明显穿桌的姿态；选择规则是与当前最佳候选接近，而不是保证绝对可执行。末端已有较深穿桌代价的候选仍可能被选中。当前抓取地图为空的诊断设置又没有把桌面、挡板加入执行路径的环境检查；所以路径计算完整，不等于物理机器人能走过去。', '',
        '4. 螺丝刀金属杆失败的两次到位误差为约 9.3、11.6 mm，接近中机械臂 link 4/5 与挡板持续接触。木勺部分失败既有手掌／手指碰桌，也有机械臂碰挡板。到位门槛目前是 5 mm／5°，但不能仅靠状态码断言放宽就能夹起；记录里还存在实际阻挡。', '',
        '5. 瓶盖 4/4 抓起，瓶身只有 1/4。瓶身三次失败均到达了要求末端位姿，但没有形成持续双指夹持。第 54 次在手指开始收拢前，手掌已碰到瓶子，瓶子移动约 15 cm、转倒约 94°；第 57 次执行期没有双指同时夹持，第 117 次仅出现 2 个物理帧的双指接触。最终均接近空夹。它们需要检查接近与闭合几何，而不是再降低部位核验标准。', '',
        '这些是日志直接证据与源码对应；尚未做“只修一个模块”的闭环对照，因此不把相关接触次数直接当作各模块的因果贡献。', '',
        '## 同一首帧的桌面估计复核', '']
    for r in details:
        if 'offline_table_filter_diagnostic' not in r:continue
        t=r['offline_table_filter_diagnostic'];g=t['selected_grasp_geometry_using_recovered_height']
        lines.append(f"- 第 {r['trial']} 次：原高度窗口 {t['original_z_window_m']} m，保留 {t['original_gated_samples']} 点；取消包围盒高度窗的离线诊断可从同一深度图找到 {t['dominant_height_samples']} 个主平面附近点，高度 {t['dominant_height_without_bbox_z_gate_m']:.4f} m。该已选抓法的手掌最低点 {g['palm_min_z_m']:.4f} m、手指最低点 {g['finger_min_z_m']:.4f} m。")
    lines += ['', '## 当前方法逐次真实失败', '',
        '| 编号 | 物体／部位 | 执行返回 | 已选候选分数 | 位置误差 mm | 旋转误差 ° | 接触证据 |', '|---:|---|---|---:|---:|---:|---|']
    for r in current_rows:
        if r['physical_success']:continue
        contact='；'.join(f"{x['kind']} / link {x['link']} / {x['contact_steps']} 帧" for x in r['execution_environment_contacts'])
        fmt=lambda v:'—' if v is None else f'{v:.1f}'
        lines.append(f"| {r['trial']} | {r['name']}／{r['task_name']} | {r['result']} | {r['selected_quality']:.3f} | {fmt(r['position_error_mm'])} | {fmt(r['rotation_error_deg'])} | {contact} |")
    lines += ['', '## 下一轮应控制的变量', '',
        '- 先保持网络、NBV、抓取候选和停止规则相同，只修桌面估计的高度筛选与失败重试；用现有锅铲场景验证桌面代价确实启用。',
        '- 再把指尖轻触桌面与手掌／机械臂明显穿桌分开处理；评价真实执行结果，不能只看规划返回 ready。',
        '- 瓶身单独检查从预抓取到闭合期间目标是否被推离，以及双指是否包住目标；共享同一后端后再比较视角评分。',
        '- 对明确受挡板阻挡的配对场景做受控“有／无挡板”诊断；这只能定位障碍因素，不能把移除障碍后的成功当成遮挡任务改进。', '',
        '复核脚本：`scripts/part_grasp/diagnose_object_execution.py`。详细逐次字段及原始文件哈希见 diagnosis.json。', '']
    (output/'README.md').write_text('\n'.join(lines))
    print(json.dumps(methods,ensure_ascii=False,indent=2))


if __name__=='__main__':main()
