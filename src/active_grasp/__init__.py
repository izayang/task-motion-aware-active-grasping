from pkgutil import extend_path

__path__ = extend_path(__path__, __name__)

from .policy import register
from .baselines import *
from .nbv import NextBestView

register("initial-view", InitialView)
register("top-view", TopView)
register("top-trajectory", TopTrajectory)
register("fixed-trajectory", FixedTrajectory)
register("nbv", NextBestView)
