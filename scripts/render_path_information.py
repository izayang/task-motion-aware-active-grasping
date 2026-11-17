"""Render actual recorded paired executions with the established audit overlay."""
import sys
from pathlib import Path
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'runtime/efficiency'))
import render_audited
render_audited.base.LABELS.update(endpoint_motion='Baseline: endpoint information',
                                path_motion='Path information + same cost')
if __name__=='__main__':render_audited.base.main()
