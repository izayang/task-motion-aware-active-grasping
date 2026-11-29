"""Build a slide-ready figure from the frozen paired outcomes."""
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.font_manager import FontProperties
from pathlib import Path

def draw(data,target):
    font=FontProperties(fname='/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc')
    font.set_size(12)
    fig,axes=plt.subplots(2,2,figsize=(11.4,7))
    fig.subplots_adjust(top=.85,bottom=.1,hspace=.65,wspace=.34,left=.13,right=.95)
    fig.suptitle('新增遮挡布局上的主动抓取：Lazy-G4 与随机可达选点',fontproperties=font,size=18,y=.965)
    for ax,(key,title,unit,scale) in zip(axes.flat,[('task','严格指定任务成功率','%',100),('clean','干净成功率','%',100),('task_s','平均任务总耗时','秒',1),('observation_cm','平均观察路程','厘米',1)]):
        vals=[data['arms'][arm][key]*scale for arm in ('lazy_g4','random_nbv')]
        bars=ax.barh(['Lazy-G4','Random-NBV'],vals,color=['#10766F','#647D91']);ax.invert_yaxis()
        ax.set_xlim(0,100 if scale==100 else max(vals)*1.25)
        ax.set_title(title+'（'+unit+'）',fontproperties=font,loc='left')
        ax.bar_label(bars,labels=[f'{v:.1f}' for v in vals],padding=3);ax.spines[['top','right','left']].set_visible(False)
        ax.set_axisbelow(True);ax.grid(axis='x',alpha=.15)
        d=data['paired'][key];lo,hi=d['layout_ci95'];du='个百分点' if scale==100 else unit
        ax.text(0,-.27,f"配对差 {d['delta']*scale:+.1f} [{lo*scale:+.1f}, {hi*scale:+.1f}] {du}",transform=ax.transAxes,fontproperties=font,fontsize=10)
    fig.text(.13,.018,'每组 200 次。差值为 Lazy-G4 减 Random-NBV，区间按布局配对重采样。',fontproperties=font,fontsize=10)
    fig.savefig(Path(target),dpi=170);plt.close(fig)
