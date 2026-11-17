"""Explicit, bounded workspace priors; no simulator or object-model access.

The caller must justify the known-free volume as a task/environment contract.
Any observed non-robot surface inside that volume disables that prior for the
rest of the trial. Unobserved points outside it remain unknown.
"""
from dataclasses import dataclass, asdict
import numpy as np


@dataclass(frozen=True)
class FreeSpacePrior:
    lower: tuple
    upper: tuple
    margin_m: float = .01
    frame: str = 'panda_link0'
    provenance: str = 'declared controlled tabletop workspace'

    def __post_init__(self):
        lo, hi = np.asarray(self.lower, float), np.asarray(self.upper, float)
        if lo.shape != (3,) or hi.shape != (3,) or not np.isfinite(np.r_[lo,hi,self.margin_m]).all():
            raise ValueError('Expected finite 3D workspace bounds')
        if self.margin_m < 0 or np.any(hi-lo <= 2*self.margin_m):
            raise ValueError('Empty or reversed prior interior')
        if self.frame != 'panda_link0' or not self.provenance.strip():
            raise ValueError('An explicit frame and provenance are required')

    def contains(self, points):
        p = np.asarray(points, float).reshape(-1,3)
        return ((p > np.asarray(self.lower)+self.margin_m) &
                (p < np.asarray(self.upper)-self.margin_m)).all(axis=1)


class WorkspaceKnowledge:
    def __init__(self, prior):
        if not isinstance(prior, FreeSpacePrior):raise TypeError('Expected FreeSpacePrior')
        self.prior = prior
        self.contradicted = False
        self.conflict_points = np.empty((0,3))

    def update_observed_surface(self, world_points):
        """World points must come from already observed, robot-masked geometry."""
        p = np.asarray(world_points, float).reshape(-1,3)
        bad = p[self.prior.contains(p)]
        if len(bad):
            self.contradicted = True
            self.conflict_points = bad[:32].copy()

    def classify(self, points, depth_free, use_prior):
        points = np.asarray(points,float).reshape(-1,3)
        observed = np.asarray(depth_free,bool)
        if observed.shape != (len(points),):raise ValueError('Depth evidence shape mismatch')
        prior = self.prior.contains(points) & (not self.contradicted)
        free = observed | (prior & bool(use_prior))
        n = len(points)
        metadata = dict(samples=n, free_samples=int(free.sum()),
            free_fraction=float(free.mean()) if n else 0.,
            observed_free_samples=int(observed.sum()),
            observed_free_fraction=float(observed.mean()) if n else 0.,
            prior_only_samples_available=int((prior & ~observed).sum()),
            prior_only_samples_used=int((prior & ~observed).sum()) if use_prior else 0,
            unresolved_samples=int((~free).sum()), use_known_free_prior=bool(use_prior),
            prior_contradicted=self.contradicted,
            criterion='same finite arm-path samples: observed free rays OR explicitly declared free volume',
            scope='actual proposed grasp trajectories only; not a full-volume safety certificate')
        return free, prior, metadata

    def describe(self):
        return dict(prior=asdict(self.prior), contradicted=self.contradicted,
                    conflict_points=self.conflict_points.tolist())
