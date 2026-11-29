import copy,json,sys,random
from pathlib import Path
from itertools import permutations
from collections import defaultdict
import yaml
root=Path.cwd();sys.path.insert(0,str(root/'benchmarks/occlusion'))
from prepare import check_assets,materialize
base=root/'outputs/g4_v2_20261128'
source=json.loads((base/'1/experiment_plan.json').read_text())['trials']
groups=defaultdict(list)
for row in source:
 if row['ablation_arm']=='focused':groups[row['object_id'],row['band']].append(row)
rng=random.Random(271129); cells=list(sorted(groups));rng.shuffle(cells)
by_object=sorted({k[0] for k in cells});bands=['light','moderate','heavy']
# Condition on task coverage without consulting physical outcomes.
for proposal in range(10000):
 selected=[rng.choice(sorted(groups[k],key=lambda r:r['case_id'])) for k in cells]
 directions=[r['task'] for r in selected]
 if directions.count('side')==2 and directions.count('top')==2 and all(len({r['part_task'] for r in selected if r['object_id']==o})==2 for o in by_object):break
else:raise ValueError('Cannot balance tasks')
orders=[['focused','lazy','random_nbv','combined'],['lazy','combined','focused','random_nbv'],['combined','random_nbv','lazy','focused'],['random_nbv','focused','combined','lazy']]
scenes={};rows=[]
for i,r in enumerate(selected):
 s=yaml.safe_load(Path(r['config']).read_text())
 for o in s['objects']:
  path=Path(o['object_id']);o['object_id']=str(path.relative_to(root)) if 'screens' in path.parts else 'data/contact_regions/simulation/'+r['object_id']
 scenes[r['scene_id']]=s
 for arm in orders[i%4]:
  x=copy.deepcopy(r);x.update(config=r['scene_id']+'.yaml',global_trial=len(rows)+1,ablation_arm=arm,observation_protocol=arm if arm in ('focused','random_nbv') else 'lazy_g4',approach_backup=arm=='combined')
  rows.append(x)
fixture=json.load(open('benchmarks/occlusion/multi400.json'))
materialize(dict(trials=rows,scenes=scenes,seed=270295,reference_algorithm_commit=fixture['reference_algorithm_commit']),check_assets(),base/'short60_balanced','short60_balanced',trial_overrides=rows,gui=False)
