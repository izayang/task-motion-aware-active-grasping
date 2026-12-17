"""Scientific summary: all-attempt success and explicitly conditional timing."""
import argparse
import json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt

METHODS=['depth_task','prior_geometry','prior_task']
LABELS=['Baseline\nDepth + task','Shared prior\nGeometry views','Shared prior\nTask views']
COLORS=['#64748b','#d48a34','#198a79']


def main():
    p=argparse.ArgumentParser();p.add_argument('run',type=Path);a=p.parse_args();dest=a.run.resolve()/'analysis'
    summary=json.loads((dest/'knowledge_summary.json').read_text());rows=json.loads((dest/'records.json').read_text())
    pairs=json.loads((dest/'knowledge_pairs.json').read_text())
    fig,axs=plt.subplots(1,3,figsize=(15,5.2),layout='constrained')
    n=[summary[m]['n'] for m in METHODS];clean=[summary[m]['strict_clean'] for m in METHODS]
    contact=[summary[m]['task']-summary[m]['strict_clean'] for m in METHODS]
    fail=[summary[m]['n']-summary[m]['task'] for m in METHODS]
    x=np.arange(3)
    axs[0].bar(x,clean,color='#198a79',label='Task success, no unintended contact')
    axs[0].bar(x,contact,bottom=clean,color='#df9f4f',label='Task success, with unintended contact')
    axs[0].bar(x,fail,bottom=np.array(clean)+contact,color='#d6dde2',label='Task failed')
    for i,(c,t) in enumerate(zip(clean,n)):
        axs[0].text(i,max(c/2,.5),f'{c}/{t}\nclean',ha='center',va='center',color='white',weight='bold')
    axs[0].set(xticks=x,xticklabels=LABELS,ylim=(0,max(n)*1.07),ylabel='Trials',title='All attempts retained')
    axs[0].legend(loc='upper center',bbox_to_anchor=(.5,-.17),fontsize=8)
    timeline=np.linspace(0,max(90,max(r['total_task_s'] for r in rows)+1),300)
    for m,label,color in zip(METHODS,LABELS,COLORS):
        group=[r for r in rows if r['method']==m]
        y=[100*sum(r['strict_clean'] and r['total_task_s']<=t for r in group)/len(group) for t in timeline]
        axs[1].step(timeline,y,where='post',label=label.replace('\n',': '),color=color,lw=2)
    axs[1].set(xlabel='Total task wall time (s)',ylabel='Clean task successes / all attempts (%)',
               ylim=(0,105),title='How many tasks finish within a deadline?')
    axs[1].grid(alpha=.2);axs[1].legend(fontsize=8,loc='lower right')
    comparisons=[('depth_task','prior_task'),('prior_geometry','prior_task')]
    for i,comparison in enumerate(comparisons):
        values=np.array([r['delta_s'] for r in pairs if tuple(r['methods'])==comparison and all(r['strict_clean'])])
        jitter=np.linspace(-.15,.15,len(values)) if len(values)>1 else np.zeros(len(values))
        axs[2].scatter(i+jitter,values,color=COLORS[i],s=30,alpha=.85)
        if len(values):
            mean=float(values.mean());axs[2].plot([i-.25,i+.25],[mean,mean],color='black',lw=2)
            axs[2].text(i,.98,f'n={len(values)}\nmean {mean:+.2f}s',transform=axs[2].get_xaxis_transform(),ha='center',va='top',fontsize=9)
    axs[2].axhline(0,color='#777',ls='--',lw=1)
    axs[2].set(xticks=[0,1],xticklabels=['Prior + task\nminus baseline','Prior + task\nminus prior + geometry'],
               ylabel='Paired total time difference (s)',title='Only pairs where both succeed cleanly')
    axs[2].margins(y=.25);axs[2].grid(axis='y',alpha=.2)
    fig.suptitle('Workspace knowledge: same task constraints and motion backend',fontsize=15)
    fig.supxlabel('Previously inspected development conditions; one repeat per method. Prior use and view scoring are separate comparisons.',fontsize=10)
    fig.savefig(dest/'workspace_comparison.png',dpi=160);fig.savefig(dest/'workspace_comparison.pdf')
    print(dest/'workspace_comparison.png')


if __name__=='__main__':main()
