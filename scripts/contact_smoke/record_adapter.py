"""Keep every fixed test asset, including ones rejected by VGN pre-screen.

The change is evaluation scene admission only and shared by both systems.
The imported recorder logs ground truth for offline analysis, not policy inputs.
"""
from pathlib import Path
import runpy
from active_grasp.simulation import Simulation
ROOT=Path(__file__).resolve().parents[2]
Simulation.check_for_grasps=lambda self,bbox: True
runpy.run_path(str(ROOT/'runtime/efficiency/record_sim.py'),run_name='__main__')
