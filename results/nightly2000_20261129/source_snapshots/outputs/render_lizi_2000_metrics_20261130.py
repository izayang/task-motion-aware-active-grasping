"""Offline presentation only: render accepted 2000-case metrics, never simulate."""
from pathlib import Path
import json,html,hashlib,datetime,shutil
ROOT=Path(__file__).resolve().parents[1];BASE=ROOT/'outputs/lizi_score_current400_20261129';OUT=BASE/'results'
def read(name):return json.loads((OUT/(name+'.json')).read_text())
def fmt(v,n=3):return '—' if v is None else f'{v:.{n}f}'
def pct(v):return fmt(v*100,2)+'%'
def table(headers,rows):return '<div class="scroll"><table><thead><tr>'+''.join('<th>'+html.escape(str(h))+'</th>' for h in headers)+'</tr></thead><tbody>'+''.join('<tr>'+''.join('<td>'+html.escape(str(c))+'</td>' for c in row)+'</tr>' for row in rows)+'</tbody></table></div>'
def distr(s):return ' / '.join(fmt(s[k]) for k in ['mean','median','p90'])
def main():
 s=read('summary');p=read('paired');contacts=read('contacts');f=read('execution_funnel');v=read('validation');a=read('metric_acceptance');inventory=read('recording_inventory')
 assert v['valid'] and v['all_contract_items_verified'] and not a['missing'] and read('coverage_errors')==[]
 names={'voi_teammate':'VOI v3.3＋队友后端','focused_teammate':'针对性评分＋队友后端','geometry_teammate':'几何 NBV＋队友后端','region_teammate':'任务区域 NBV＋队友后端','voi_current':'VOI v3.3 评分＋用户后端'}
 body='<h1>2000 次实验：五组完整指标</h1><p>每组 400 个相同场景，顺序、种子、资产和部位标注固定。主成功要求稳定抓起且指定部位合格；有方向要求时还须方向合格。抓错部位计失败，碰撞单独报告。</p>'
 body+='<nav><a href="#primary">主结果</a> · <a href="#paired">共同严格成功配对</a> · <a href="#all">全尝试</a> · <a href="#contacts">接触</a> · <a href="#subgroups">分组</a> · <a href="#audit">验收与原始记录</a></nav>'
 body+='<h2 id="primary">严格任务成功（主指标）</h2><p>下面时间与运动只使用各组自身严格成功案例。均值 / 中位数 / P90；时间为 search_time + grasp_time。</p>'
 body+=table(['方法','严格成功','成功率 [Wilson 95%]','任务秒：均值 / 中位数 / P90','观察米：均值 / 中位数 / P90','关节弧度：均值 / 中位数 / P90'],[[names[m],f'{x["successes"]}/{x["n"]}',f'{pct(x["rate"])} [{pct(x["wilson95"][0])}, {pct(x["wilson95"][1])}]',distr(x['own_success_distributions']['task_s']),distr(x['own_success_distributions']['observation_m']),distr(x['own_success_distributions']['total_joint_rad'])] for m,x in s['primary_table'].items()])
 body+='<h2>分开报告的结果口径</h2>'+table(['方法','物理抓起','严格部位','严格任务','干净任务','抓起但任务不合格','自身物理成功均时 / 秒'],[[names[m],x['outcomes']['physical']['successes'],x['outcomes']['part_success']['successes'],x['outcomes']['task_success']['successes'],x['outcomes']['clean_task_success']['successes'],x['outcomes']['physical']['successes']-x['outcomes']['task_success']['successes'],fmt(x['outcomes']['physical']['mean_s'])] for m,x in s['groups'].items()])
 body+='<p>各率分母均为 400；各口径完整 Wilson 区间及效率分布见 summary.json。冻结部位规则：最后 30 帧（0.5 秒）按每根手指累计接触力，至少 50% 位于指定区域或既有指垫尺度曲面边界邻域，允许偶发跨界接触。</p>'
 body+='<h2 id="paired">同场景配对：共同严格任务成功</h2><p>差值统一为左组减右组；成功率更高为胜，时间更低为胜。点位 95% 区间使用 40,000 次场景配对 bootstrap，种子 271202；不能用不同成功集合的均值差代替此表。</p>'
 rows=[]
 for x in p.values():
  rate=x['teammate_metrics']['task_success'];t=x['common_strict_task_success_time'];delta=t['difference']
  rows.append([names[x['left']]+' − '+names[x['right']],f'{100*rate["delta"]:+.2f} [{100*rate["ci95"][0]:+.2f}, {100*rate["ci95"][1]:+.2f}]',f'{rate["wins"]}/{rate["losses"]}/{rate["ties"]}',t['n'],fmt(t['left'])+' / '+fmt(t['right']),f'{delta["delta"]:+.3f} [{delta["ci95"][0]:+.3f}, {delta["ci95"][1]:+.3f}]',f'{delta["wins"]}/{delta["losses"]}/{delta["ties"]}'])
 body+=table(['左组 − 右组','严格成功差 / 百分点 [95%]','成功胜/负/平','共同严格 N','左 / 右均时（秒）','时间差 / 秒 [95%]','时间胜/负/平'],rows)
 body+='<p>共同物理成功时间、两种共同成功集合的运动差、全尝试指标及失败原因配对差均保留在 paired.json。旧版运动/接触指标为 5,000 次；旧版二项和分阶段接触指标为 10,000 次，未混称为 40,000 次。</p>'
 body+='<h2 id="all">全尝试耗时与观察代价</h2><p>每组全部 400 次，包括失败；单元格为均值 / 中位数 / P90。MoveIt 是视角路径规划调用计数，沿用队友 Markdown 定义。</p>'
 fields=['task_s','search_time','grasp_time','moves','moveit_calls','order_s','view_frames','observation_cm','drop']
 body+=table(['方法',*fields],[[names[m],*[distr(x['all_attempt_distributions'][k]) for k in fields]] for m,x in s['groups'].items()])
 body+='<h2>执行交接与损失</h2>'+table(['方法','交接','执行事件进入','启动事件','有实际关节运动','物理抓起','严格成功','进入后物理失败','进入后严格失败'],[[names[m],x['handed_to_executor'],x['actual_execution_entry'],x['arm_motion_start_event'],x['arm_motion_started'],x['pickups'],x['strict_task_successes'],x['failed_after_entry'],x['strict_failed_after_entry']] for m,x in f.items()])
 body+='<p>“实际关节运动”由活动执行阶段原始七关节位移验证，启动事件另列；完整位移、采样帧数与执行时间保留。</p>'
 body+='<h2 id="contacts">接触比较：明确分母</h2><p>未执行时没有执行碰撞，不能直接解读为避障更好。接触并不直接取消主成功；干净任务成功另列。</p>'
 for x in contacts.values():
  body+='<h3>'+html.escape(names[x['left']]+' − '+names[x['right']])+'</h3>';rows=[]
  cohorts={**x['cohorts'],'common_strict_task_success':x['common_strict_task_success']}
  labels={'all_cases':'全案例','both_entered':'双方进入执行','common_success':'共同物理成功','common_strict_task_success':'共同严格成功'}
  for cohort,metrics in cohorts.items():
   for metric,y in metrics.items():rows.append([labels[cohort],metric,y['n'],fmt(y['current_mean'],4),fmt(y['original_mean'],4),fmt(y['current_minus_original'],4),str(y['paired_bootstrap95'])])
  body+=table(['分母集合','指标','配对 N','左组','右组','左减右','95% CI（5000次）'],rows)
 body+='<h3>按阶段：接触数 / 全部案例；接触数 / 到达阶段案例</h3>'
 body+=table(['方法','阶段','接触 / 全部','接触 / 到达','非手指接触案例','峰值合力 N：均值 / 中位数 / P90'],[[names[m],stage,f'{z["contact_episodes"]}/{z["all_attempts"]}',f'{z["contact_among_reached"]}/{z["reached_episodes"]}',z['nonfinger_contact_episodes'],distr(z['peak_force_n_among_contact'])] for m,x in s['groups'].items() for stage,z in x['stage_contacts'].items()])
 body+='<p>分阶段穿透、接触采样时长、峰值法向力、遮挡物位移、逐指区域受力占比和目标受扰动均见 cases.json / strict_audits.json；保留无接触与未到达阶段的区别。</p>'
 body+='<h2 id="subgroups">物体、部位、遮挡强度与障碍数分组</h2><p>单元格优先给严格成功数 / 分母及自身严格成功均时；另列物理抓起数。</p>'
 for field,values in s['subgroups'].items():
  body+='<h3>'+html.escape(field)+'</h3>'+table(['组别',*names.values()],[[label,*[f'严格 {cells[m]["strict_task"]["successes"]}/{cells[m]["n"]}, {fmt(cells[m]["strict_task"]["mean_s"])} s；物理 {cells[m]["pickups"]}' for m in names]] for label,cells in values.items()])
 body+='<h2>重建覆盖</h2>'+table(['方法','初始覆盖均值','最终覆盖均值','覆盖增量均值','观察距离 0.25 / 0.5 / 0.75 / 1 米处均值'],[[names[m],fmt(x['coverage']['initial_coverage']['mean'],4),fmt(x['coverage']['final_coverage']['mean'],4),fmt(x['coverage']['coverage_gain']['mean'],4),' / '.join(fmt(x['coverage_at_m'][str(b)]['mean'],4) for b in [.25,.5,.75,1.])] for m,x in s['groups'].items()])
 body+='<p>全部 2000 案例覆盖计算完成，coverage_errors.json 为空；逐帧覆盖曲线、深度与位姿对齐误差仍完整保留。</p>'
 body+='<h2 id="audit">验收、异常与原始记录</h2><p>原始 2000 次记录全部保留。追加组 case 264（第327次）在运行时结束帧仅抬高约 0.074 mm，随后 finished 阶段记录继续约 3.28 秒才抬起；仍算失败。离线修复对齐运行时审计帧，未更改算法、阈值或部位评估器，未重跑仿真。</p>'
 body+=table(['方法','案例','深度标签相机观测帧','物理帧','视角决策'],[[names[m],x['cases'],x['observation_frames'],x['physics_frames'],x['view_decisions']] for m,x in v['recording_counts'].items()])
 body+='<p>逐项指标验收：'+str(sum(len(x) for x in a['checks'].values()))+' 项通过。原始深度、标签、相机位姿、候选接触证据、评分、计划路径和物理轨迹的准确路径见 recording_inventory.json。物理记录中零接触帧保留为空列表。</p><ul>'
 for file in sorted(OUT.glob('*.json')):body+=f'<li><a href="{file.name}">{file.name}</a></li>'
 for file in ['source_restoration.json','offline_analysis_revision_001.json','reporting_policy_amendment_20261130.json']:body+=f'<li><a href="../{file}">{file}</a></li>'
 body+='</ul><h2>比较边界与历史参考</h2><p>前四组共享队友 v3.3 后端，替换视角排序；追加组是队友评分移植到用户后端。反馈、候选、停止与规划不同，不能称为单一执行函数消融。原400场景是复用开发集，每个配置每场景一次，不能推断多轮稳定性。</p><p>队友公开历史汇总：物理326/400、严格322/400、物理成功均时19.059秒。此次 VOI＋队友后端物理317/400、严格315/400；只有公开汇总，未验证同版本逐案例一致率。</p>'
 body+='<details><summary>完整定义与重采样口径</summary><pre>'+html.escape(json.dumps(s['definitions'],ensure_ascii=False,indent=2))+'</pre></details>'
 page='<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width"><title>2000次实验 · 严格部位成功与完整指标</title><style>body{font:16px/1.65 system-ui;max-width:1600px;margin:30px auto;padding:24px;color:#17212b}h1,h2,h3{line-height:1.25}h2{margin-top:48px}nav{padding:14px;background:#eaf2f5}a{color:#145a86}.scroll{overflow-x:auto;margin:20px 0}table{border-collapse:collapse;width:100%;font-size:14px}th,td{padding:9px;border:1px solid #ccd5dd;text-align:left;white-space:nowrap}th{background:#eaf2f5}tbody tr:nth-child(even){background:#f7f9fa}pre{white-space:pre-wrap;overflow-wrap:anywhere}details{margin-top:32px}</style>'+body+'</html>'
 archive=BASE/'offline_revision_001'/'index.before_presentation_revision.html'
 if not archive.exists():shutil.copy2(OUT/'index.html',archive)
 (OUT/'index.html').write_text(page)
 receipt=dict(created_utc=datetime.datetime.now(datetime.timezone.utc).isoformat(),scope='presentation only, read accepted JSON metrics',source=str(Path(__file__)),source_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),index_sha256=hashlib.sha256(page.encode()).hexdigest(),prior_index=str(archive),data_changed=False)
 (BASE/'offline_presentation_revision_001.json').write_text(json.dumps(receipt,indent=2)+'\n')
 print('STRICT PRIMARY REPORT RENDERED')
if __name__=='__main__':main()
