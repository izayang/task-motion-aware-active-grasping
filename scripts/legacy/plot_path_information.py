"""Static research plot: deadline success retains failures in the denominator."""
import argparse
import json
from pathlib import Path
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt


def main():
    parser=argparse.ArgumentParser();parser.add_argument('run',type=Path)
    out=parser.parse_args().run.resolve()/'analysis'
    rows=json.loads((out/'records.json').read_text())
    pairs=json.loads((out/'path_pairs.json').read_text())
    fig,axes=plt.subplots(1,2,figsize=(11,4.3),layout='constrained')
    colors=['#42699b','#bf6a27']
    for method,label,color in zip(('endpoint_motion','path_motion'),('Endpoint baseline','Path information'),colors):
        group=[r for r in rows if r['method']==method]
        successes=sorted(r['total_task_s'] for r in group if r['strict_clean'])
        x=np.r_[0.,successes,90.];y=np.r_[0.,np.arange(1,len(successes)+1)/len(group),len(successes)/len(group)]
        axes[0].step(x,y,where='post',label=f'{label}: {len(successes)}/{len(group)}',color=color,lw=2)
    axes[0].set(xlabel='Wall time excluding reset (s)',ylabel='Clean task successes / all attempts',
                xlim=(0,90),ylim=(0,1.05),title='Task completion within a time limit')
    axes[0].legend(loc='lower right',fontsize=9)
    clean=[p for p in pairs if all(p['strict_clean'])]
    if clean:
        a=np.array([p['total_s'] for p in clean]);maximum=max(60.,float(a.max())+3)
        axes[1].plot([0,maximum],[0,maximum],color='#808080',ls='--',lw=1,label='Equal time')
        axes[1].scatter(a[:,0],a[:,1],c='#42699b',s=45,alpha=.8,edgecolors='white')
        axes[1].set(xlim=(0,maximum),ylim=(0,maximum))
    axes[1].set(xlabel='Endpoint baseline completion time (s)',ylabel='Path information completion time (s)',
                title=f'Both cleanly successful: {len(clean)} pairs')
    axes[1].text(.04,.94,'Below line = path method faster',transform=axes[1].transAxes,va='top',fontsize=9)
    for ax in axes:
        ax.grid(alpha=.2);ax.spines[['top','right']].set_visible(False)
    fig.suptitle(f'{len(rows)} attempts on previously inspected development conditions',fontsize=12)
    fig.savefig(out/'completion_comparison.png',dpi=180)
    fig.savefig(out/'completion_comparison.pdf')
    print(out/'completion_comparison.png')


if __name__=='__main__':main()
