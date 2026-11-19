"""Offline-only physical contact audit. Never imported by an online controller."""
import argparse
from collections import Counter
import hashlib
import json
from pathlib import Path
import numpy as np
from scipy.spatial.transform import Rotation
import trimesh

REPO = Path(__file__).resolve().parents[2]
DATA = REPO/'data/contact_regions'
METHODS = {'original': '原版 ActiveGrasp', 'current_relaxed': '旧开发版（完整动作检查）',
           'author_aligned': '新开发版（原版抓取流程）'}


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def closest(mesh, points):
    # Exact search over ALL triangles, preserving source face order. No rtree needed.
    triangles = mesh.triangles
    indices, distances = [], []
    for point in points:
        surface = trimesh.triangles.closest_point(triangles, np.broadcast_to(point, (len(triangles), 3)))
        d2 = np.sum((surface-point)**2, axis=1)
        index = int(np.argmin(d2))
        indices.append(index); distances.append(float(np.sqrt(d2[index])))
    return np.asarray(indices), np.asarray(distances)


def contacts_on_target(frame):
    for c in frame['contacts']:
        if c['body_a'] == frame['robot_uid'] and c['body_b'] == frame['target_uid']:
            link, point = c['link_a'], c['point_b']
        elif c['body_b'] == frame['robot_uid'] and c['body_a'] == frame['target_uid']:
            link, point = c['link_b'], c['point_a']
        else:
            continue
        if link in (9, 10):
            yield link, point, c['normal_force_n']


def audit_contacts(row, physics, tolerance=.003, annotation_provider=None):
    oid = row['object_id']
    asset = json.loads((DATA/'simulation'/oid/'asset.json').read_text())
    if annotation_provider is None:
        annotation = json.loads((DATA/'annotations'/f'{oid}.json').read_text())
        labels = np.load(DATA/'annotations'/f'{oid}.npz')['face_part_ids']
    else:
        annotation, labels = annotation_provider.get(oid)
    mesh = trimesh.load(REPO / asset['source_obj'], process=False)
    assert sha(REPO / asset['source_obj']) == annotation['source_obj_sha256']
    assert len(labels) == len(mesh.faces)
    # Stable end-of-trial contact is the part-compliance measure. Failed trials
    # are still described using their last contacting frame, never counted successes.
    if row['physical_success']:
        selected = physics[-30:]
        scope = 'last 30 physics frames (0.5s) of successful lift'
    else:
        selected = next(([f] for f in reversed(physics) if list(contacts_on_target(f))), [])
        scope = 'last finger-target contacting frame; failure diagnostic only'
    points, links, forces, steps = [], [], [], []
    bilateral_every_frame = bool(selected)
    for f in selected:
        pose = f['objects'][f['object_uids'].index(f['target_uid'])]
        rotation = Rotation.from_quat(pose[1]).as_matrix()
        cs = list(contacts_on_target(f))
        bilateral_every_frame &= {9,10}.issubset({c[0] for c in cs})
        for link, point, force in cs:
            points.append((np.asarray(point)-pose[0]) @ rotation + asset['source_center_m'])
            links.append(link); forces.append(force); steps.append(f['step'])
    ids, distances = closest(mesh, points)
    part_ids = np.where(distances <= tolerance, labels[ids], 0).astype(int) if len(ids) else np.empty(0,int)
    part_names = {int(k):v for k,v in annotation['parts'].items()}; part_names[0]='未确定（距视觉表面超过3mm）'
    finger_parts = {str(link): [part_names[int(x)] for x in sorted(set(part_ids[np.asarray(links)==link]))] for link in (9,10)}
    tasks = {t['id']: dict(name=t['name'], allowed_parts=t['allowed_parts'],
                posthoc_compatible_success=bool(row['physical_success'] and bilateral_every_frame and
                    len(part_ids) and all(int(x) in t['allowed_parts'] for x in part_ids))) for t in annotation['tasks']}
    return dict(scope=scope,contact_distance_tolerance_m=tolerance,
        bilateral_every_audited_frame=bilateral_every_frame, finger_parts=finger_parts,
        max_surface_distance_m=float(distances.max()) if len(distances) else None,
        unknown_contacts=int(np.count_nonzero(part_ids==0)), tasks=tasks,
        samples=[dict(step=int(s),finger=int(l),part=int(p),part_name=part_names[int(p)],
                      surface_distance_m=float(d),force_n=float(f),source_point=point.tolist(),source_face=int(face))
            for s,l,p,d,f,point,face in zip(steps,links,part_ids,distances,forces,points,ids)])


def failure_reason(row, physics):
    if row['physical_success']: return '抓起并保持'
    if row['selected_angle_deg'] is None:
        return '未选出可执行抓取：'+row['stop_reason']
    phases={f['phase'] for f in physics}
    if 'grasp_execution' not in phases: return '执行前停止：'+row['stop_reason']
    if row['audit']['max_hold_steps'] > 0: return '曾抬起并双指接触，但未保持到结束'
    if row['audit']['first_bilateral_contact_angle_deg'] is None:
        return '进入执行，但未形成双指接触'
    return '有双指接触，但未完成稳定抬升'


def main():
    parser=argparse.ArgumentParser(); parser.add_argument('run',type=Path); args=parser.parse_args()
    base=args.run.resolve(); out=base/'analysis'; out.mkdir(exist_ok=True)
    records=json.loads((base/'trial_records.json').read_text())
    plan=json.loads((base/'experiment_plan.json').read_text())
    alignment='execution_ablation' in plan
    metadata=json.loads((base/'state_recordings.json').read_text())
    result=[]
    for row in records:
        meta=next(m for m in metadata if m['trial']==row['global_trial']-1)
        physics_path=base/meta['physics_file']; state_path=base/meta['state_file']
        physics=[json.loads(line) for line in physics_path.read_text().splitlines()]
        contact=audit_contacts(row,physics)
        extents=np.subtract(row['audit']['bbox_max'],row['audit']['bbox_min'])
        item={k:row[k] for k in ['global_trial','scene_id','object_id','object_name','method','config','physical_success','vgn_calls','stop_reason']}
        item.update(execution_result=row['official']['result'],
            execution_profile=row.get('grasp_execution_profile','checked'),
            entered_grasp_execution=any(f['phase']=='grasp_execution' for f in physics),
            total_task_s=float(row['official'].get('search_time',0)+row['official'].get('grasp_time',0)),
            search_time_s=row['official'].get('search_time',0),grasp_time_s=row['official'].get('grasp_time',0),
            bbox_extents_m=extents.tolist(),tsdf_extent_exceeded=bool(np.any(extents[:2]>.3) or extents[2]>.25),
            final_lift_m=row['audit']['final_lift_m'],failure_reason=failure_reason(row,physics),
            support_contact_steps=row['audit']['robot_support_contact_steps'],
            nonfinger_target_contact_steps=row['audit']['nonfinger_target_contact_steps'],
            source_state_file=str(state_path),state_sha256=sha(state_path),physics_file=str(physics_path),
            physics_sha256=sha(physics_path),contact_audit=contact,
            view_decisions=len(row['path_decisions']),
            max_candidate_count=max((t.get('candidate_count',0) for t in row['observation_trace']),default=0) if row['method']!='original' else None,
            validation_results=Counter(v.get('result','unknown') for v in row['validation_trace']),
            validation_failures=Counter(a.get('reason','unknown') for v in row['validation_trace']
                for c in v.get('candidates',[]) for a in c.get('attempts',[]) if a.get('reason')!='ready'))
        result.append(item)
        print(item['global_trial'],item['method'],item['physical_success'],contact['finger_parts'],flush=True)
    (out/'records.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n')
    summary={m:dict(trials=len(rs:=[r for r in result if r['method']==m]),successes=sum(r['physical_success'] for r in rs),
                mean_task_time_s=float(np.mean([r['total_task_s'] for r in rs])),
                mean_frames=float(np.mean([r['vgn_calls'] for r in rs]))) for m in METHODS
                if any(r['method']==m for r in result)}
    (out/'summary.json').write_text(json.dumps(summary,ensure_ascii=False,indent=2)+'\n')
    lines=['# 已标注物体：无部位约束拾取诊断（2026-11-17）','',
        '**本轮没有把部位标注输入算法。以下接触区域结果是执行后的核验，不是指定部位抓取成功率。**','',
        '正式测试每件物体两种固定朝向（0°、90°）；单物体、无额外遮挡；保持原模型尺度。具体本批物体与朝向以逐次表为准。原版源码未改动；共同测试适配器关闭了 reset 阶段的 VGN 可抓取预筛，以免提前排除困难物体。',
        '', '开发版保留现有反馈检查、接触信息评分和 0.25 运动时间代价，放宽未知区域检查。本轮允许所有接近方向。已知几何、机器人自碰撞和物理接触仍存在。两者是完整系统对比，多处模块不同，不能把差异归因于某一项评分。','',
        '成功标准：目标最终抬高超过 2 cm，两指最终都在接触，且连续保持至少 30 个 60 Hz 物理帧（0.5 秒）。时间为搜索加执行的墙钟时间，不含重置；帧数是融合 RGB-D / VGN 推理次数，不是独立观察位置数量。','',
        '## 汇总','', '| 系统 | 抓起成功 | 平均总耗时（全部尝试） | 平均观测帧数 |','|---|---:|---:|---:|']
    if alignment:
        lines[6]='两个开发组的相机地图、相机运动规划、VGN、观测评分、0.25 运动时间代价、稳定判据和不限方向任务相同。旧组保留目标几何分离与完整接近/抬升检查；新组选择稳定抓取后直接调用原版抓取流程：局部 TSDF 凸包规划预抓取，然后清除规划地图并执行接近、闭合和抬升。新组沿用开发版 RRTConnect，原版参照组沿用 RRTstar。改变的是整个抓取检查/执行分支，不能归因于某一个距离阈值。实体碰撞一直开启。'
    for m,s in summary.items(): lines.append(f"| {METHODS[m]} | {s['successes']}/{s['trials']} | {s['mean_task_time_s']:.1f} s | {s['mean_frames']:.1f} |")
    lines+=['','## 逐次结果','','| 编号 | 物体与朝向 | 系统 | 结果 | 总耗时 | 帧数 | 手指 9 / 10 接触区域 |','|---:|---|---|---|---:|---:|---|']
    for r in result:
        c=r['contact_audit']; parts=' / '.join('、'.join(c['finger_parts'][str(l)]) or '无接触' for l in (9,10))
        lines.append(f"| {r['global_trial']} | {r['scene_id']} | {METHODS[r['method']]} | {r['failure_reason']} | {r['total_task_s']:.1f}s | {r['vgn_calls']} | {parts} |")
    lines+=['','## 事后符合哪些接触区域','','两指在成功结束前最后 0.5 秒的所有显著接触点（法向力 >0.01 N）必须属于允许区域的并集。碰撞表面点到原视觉网格的最短距离超过 3 mm 时标成未确定，不强行赋部位。最近面搜索覆盖全部原始三角形；每帧按当时物体姿态转换。','',
        '| 成功试验 | 事后满足的部位配置 |','|---|---|']
    for r in result:
        if r['physical_success']:
            names=[x['name'] for x in r['contact_audit']['tasks'].values() if x['posthoc_compatible_success']]
            lines.append(f"| {r['global_trial']}：{r['scene_id']} | {'、'.join(names) or '无（或接触区域未确定）'} |")
    lines+=['','## 开发版执行前失败证据','','下表统计检查记录。一个候选可能检查多个夹爪对称姿态和 IK 分支，次数不等于独立抓取次数。known_collision 是规划地图中的碰撞判断，不能据此断言真实几何一定碰撞。target_geometry_unresolved 表示地图中未识别出可给予手指接触许可的目标几何。','',
        '| 编号 | 物体 | 单帧最多候选 | 检查结果计数 | 动作分支失败原因 |','|---:|---|---:|---|---|']
    for r in result:
        if r['method']!='original' and not r['physical_success']:
            lines.append(f"| {r['global_trial']} | {r['object_name']} | {r['max_candidate_count']} | {dict(r['validation_results'])} | {dict(r['validation_failures'])} |")
    lines+=['','## 边界与复核入口','',
        '- 每个物体、每种方法只有 2 次，是能力摸底，不能估计稳定成功率。杯子预跑单独保留在 pilot_mug，不混入本表。固定场景与随机种子不保证异步控制、规划与帧采样逐次完全一致。',
        ('- 这批试验结束后才渲染视频。时间仍是小样本诊断，不能据此给出普遍加速结论。' if alignment else
         '- 部分试验期间同时进行了离线视频渲染，时间只作诊断，不作为受控加速比结论。'),
        '- 按用户后续要求，杯口已并入内、外壁标签；仅重算离线接触核验，原始抓取轨迹和物理成功结果不变。',
        '- 正式运行环境 compute.json 确认 CUDA 可用（PyTorch 2.7.1+cu128，RTX 5080）。沙箱内单独诊断访问不到 GPU，不代表仿真进程无法使用 GPU；此前 CPU 表述已纠正。',
        '- 碰撞网格采用 VHACD，质量与转动惯量是公开记录的近似设置，没有做真实物体动力学标定。',
        '- 锤子和锅铲可能超出作者 0.3 m TSDF 范围。未偷偷缩小模型；逐次 bbox 和越界标记见 records.json。',
        '- 成功抬起并不代表工具已完成使用任务；部位合规也不代表功能操作成功。',
        '- 未测试部位条件化 NBV、外部遮挡、自动部位识别或物体姿态估计。',
        '- 原始输入与源码哈希：../experiment_plan.json、../protocol.json；原始控制日志 ../controller.log；接触逐帧证据 ../physics_trial_*.jsonl。',
        '- records.json 保留原始状态文件哈希、逐指部位、表面距离和接触点；本分析代码从未参与在线决策。','']
    (out/'report.md').write_text('\n'.join(lines))


if __name__=='__main__': main()
