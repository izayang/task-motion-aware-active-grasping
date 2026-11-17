"""Replay actual recorded states with the existing grasp/contact audit overlay."""
import sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'runtime/efficiency'))
import render_audited
render_audited.base.LABELS.update(depth_task='Baseline: depth evidence + task views',
    prior_geometry='Same workspace prior + geometry views',
    prior_task='Same workspace prior + task views')
if __name__=='__main__':render_audited.base.main()
