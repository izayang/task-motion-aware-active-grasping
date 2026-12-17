"""Plot actual first-frame measurements and the old selected palm mesh."""
import json,sys
from pathlib import Path
from types import ModuleType
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
ROOT=Path(__file__).resolve().parents[2]
package=ModuleType('active_grasp');package.__path__=[str(ROOT/'src/active_grasp')];sys.modules['active_grasp']=package
from active_grasp.support_grasp_cost import estimate_support,SupportGraspCost
from active_grasp.graspgen_geometry import author_postprocessed_pose
rows=json.loads((ROOT/'outputs/catalog_coverage_20261118/combined/analysis/evaluation_records.json').read_text())
r=next(x for x in rows if x['global_trial']==30)
with np.load(ROOT/r['block_directory']/f"observations_{r['block_trial']:02d}.npz") as data:
 depth,labels,pose=data['depths'][0],data['labels'][0],data['poses'][0];fx,fy,cx,cy=data['intrinsic'][:4]
yy,xx=np.mgrid[0:depth.shape[0]:3,0:depth.shape[1]:3];z=depth[yy,xx]
keep=(labels[yy,xx]==0)&np.isfinite(z)&(z>.02)&(z<.99)
u,v,z=xx[keep],yy[keep],z[keep]
pts=np.c_[(u-cx)*z/fx,(v-cy)*z/fy,z]@pose[:3,:3].T+pose[:3,3]
lo,hi=np.array(r['audit']['bbox_min']),np.array(r['audit']['bbox_max'])
outside=(pts[:,0]<lo[0])|(pts[:,0]>hi[0])|(pts[:,1]<lo[1])|(pts[:,1]>hi[1]);pts=pts[outside]
height,info=estimate_support(depth,labels,pose,dict(fx=fx,fy=fy,cx=cx,cy=cy),lo,hi)
selected=next(c for c in r['validation_trace'][-1]['candidates'] if c['result']=='ready')
hand=author_postprocessed_pose(np.array(selected['pose']));hand[:3,3]-=.065*hand[:3,2]
vertices=SupportGraspCost().palm@hand[:3,:3].T+hand[:3,3];palm=vertices[vertices[:,2].argmin()]
fig,axes=plt.subplots(1,2,figsize=(10,4.2),dpi=160)
ax=axes[0]
ax.axvspan((lo[2]-.08)*100,(lo[2]+.06)*100,color='#f2a0a0',alpha=.45,label='Old ROI-based height window')
ax.hist(pts[:,2]*100,bins=np.arange(4,40,.2),color='#5988b2')
ax.axvline(height*100,color='#13876c',lw=2,label=f'Visible table: {height*100:.1f} cm')
ax.set(xlim=(4,40),xlabel='World-frame height (cm)',ylabel='Non-target depth points',title='Same initial depth image');ax.legend(fontsize=8)
ax=axes[1];ax.scatter(pts[::4,0],pts[::4,2]*100,s=3,c='#b0bdc8',label='Measured background surfaces')
ax.axhline(height*100,color='#13876c',lw=2,label='Measured table')
ax.axhline((lo[2]+.06)*100,color='#bf4242',ls='--',label='Old allowed upper bound: 18.6 cm')
ax.axhline(lo[2]*100,color='#bf4242',ls=':',label='Search-box bottom: 12.6 cm')
ax.scatter([palm[0]],[palm[2]*100],marker='x',s=70,c='#cf342e',label='Old selected palm lowest vertex')
ax.set(xlim=(.15,.85),ylim=(0,42),xlabel='World x (m)',ylabel='World height (cm)',title='Search-box bottom is not the tabletop');ax.legend(fontsize=7,loc='upper right')
fig.tight_layout();fig.savefig(ROOT/'results/development/execution_repair_20261118/table_filter_bug.png')
print(dict(table=info,palm_lowest_vertex=palm.tolist()))
