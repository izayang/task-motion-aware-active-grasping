"""Associate archived GOAL_STATE_INVALID attempts with their MoveIt goal-tree logs."""
import argparse
from collections import Counter
import json
from pathlib import Path
import re


CONTACT = re.compile(r"Found a contact between '([^']+)' \(type '([^']+)'\) and '([^']+)' \(type '([^']+)'\)")
HAND = {'panda_hand','panda_leftfinger','panda_rightfinger'}


def category(contact):
    a, kind_a, b, kind_b = contact
    if kind_a == kind_b == 'Robot link':
        return 'robot_self'
    link, obj = (a,b) if kind_a == 'Robot link' else (b,a)
    part = 'hand' if link in HAND else 'arm'
    subject = ('table' if obj.startswith('support') else 'target' if obj == 'target_visible_surface'
               else 'environment')
    return f'{part}_{subject}'


def audit(source):
    group = json.loads((source/'experiment_group.json').read_text())
    pairs = set(map(tuple,group['historical_timeouts']))
    result = []
    for name in group['shards']:
        shard = source/name
        log = shard/'ros_logs/latest/rosout.log'
        entries = []
        for line in log.read_text(errors='replace').splitlines():
            parts = line.split(maxsplit=3)
            if len(parts) == 4 and parts[2] == '/move_group':
                entries.append((float(parts[0]),parts[3]))
        entries.sort()
        for row in json.loads((shard/'trial_records.json').read_text()):
            if not row['method'].endswith('_long') or (row['case_id'],row['method'][:2]) not in pairs:
                continue
            for event in row['validation_trace']:
                attempts = event['candidates']
                for index, attempt in enumerate(attempts):
                    if attempt.get('planning_failure', {}).get('moveit_error_code') != -27:
                        continue
                    start = attempt['executor']['planning_stages']['pregrasp']['epoch_s']
                    end = start + attempt['planning_wall_s']
                    if index+1<len(attempts):
                        end = min(end,attempts[index+1]['executor']['planning_stages']['pregrasp']['epoch_s'])
                    window = [(t,msg) for t,msg in entries if start<=t<=end]
                    requests = [t for t,msg in window if 'Planning request received for MoveGroup action' in msg]
                    failures = [t for t,msg in window if 'Unable to sample any valid states for goal tree' in msg]
                    matched = len(requests)==len(failures)==1 and requests[0]<=failures[0]
                    contacts = set()
                    if matched:
                        for t,msg in window:
                            if requests[0]<=t<=failures[0] and (match:=CONTACT.search(msg)):
                                contacts.add(match.groups())
                    result.append(dict(case=row['case_id'], method=row['method'], shard=name,
                        trial=row['global_trial'], rank=attempt['rank'], track_id=attempt['track_id'],
                        planner_window_matched=matched, logged_contacts=sorted(contacts),
                        categories=sorted({category(p) for p in contacts}),
                        server_log=str(log), window_epoch_s=[start,end]))
    return dict(n=len(result), matching_requests=sum(r['planner_window_matched'] for r in result),
                with_logged_contacts=sum(bool(r['logged_contacts']) for r in result),
                by_categories=dict(Counter('+'.join(r['categories']) or 'unobserved' for r in result)),
                attempts=result)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('source',type=Path)
    p.add_argument('--output',type=Path,required=True)
    args=p.parse_args()
    result=audit(args.source)
    args.output.write_text(json.dumps(result,indent=2)+'\n')
    print({key:value for key,value in result.items() if key != 'attempts'})
