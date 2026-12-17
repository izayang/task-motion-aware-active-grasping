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
            explanation='Execution incomplete. Recorded in this phase '+', '.join(
                ('Table' if x['kind']=='table' else 'Occluder')+f"—Robot link {x['link']}" for x in execution_contacts)
        elif movement_failed:explanation='Execution stopped without recorded scene contact. Check control/self-collision'
        else:explanation=row['failure_reason']
        results.append(dict(trial=row['global_trial'],method=row['method'],scene=row['scene_id'],
            part_task=row['part_task'],task_success=row['task_success'],official_result=row['official']['result'],
            explanation=explanation,contacts_by_link_and_phase=evidence,
            observation_environment_contact=any(ph in ('observation','observation_motion','view_planning')
                 and kind in ('table','non_target') for ph,kind in phase_steps),
            grasp_environment_contact=bool(execution_contacts),
            failed_motion_with_environment_contact=bool(movement_failed and execution_contacts)))
    out=base/'analysis';(out/'phase_contact_audit.json').write_text(json.dumps(results,ensure_ascii=False,indent=2)+'\n')
    lines=['# Failure stage and recorded contacts','',
        'Evidence comes from physics logs. Planning failure alone does not imply contact. Execution failures with environmental contact are listed separately. Logged phases do not resolve approach/closure at each control cycle.',
        '', 'Robot link 8 is the palm, 9/10 are fingers and 3–6 are arm links. Frames count contacts above 0.01 N normal force. The simulated forces lack physical calibration.',
        '', '| Method | Trials | Scene contact during observation | Scene contact during grasp | Motion failed with scene contact |',
        '|---|---:|---:|---:|---:|']
    for method in dict.fromkeys(r['method'] for r in results):
        rs=[r for r in results if r['method']==method]
        lines.append(f"| {NAMES[method]} | {len(rs)} | {sum(r['observation_environment_contact'] for r in rs)} | {sum(r['grasp_environment_contact'] for r in rs)} | {sum(r['failed_motion_with_environment_contact'] for r in rs)} |")
    lines+=['','## Failed trials','','| ID | Method | Scenes/Part | Direct evidence |','|---:|---|---|---|']
    for r in results:
        if not r['task_success']:lines.append(f"| {r['trial']} | {NAMES[r['method']]} | {r['scene']}/{r['part_task']} | {r['explanation']} |")
    (out/'failure_phases.md').write_text('\n'.join(lines)+'\n')
    print('Audited',len(results),'trials')


if __name__=='__main__':main()
