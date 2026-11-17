"""Use explicit workspace knowledge in the existing grasp evidence gate.

No change to VGN, collision geometry, candidate poses, motion planner,
stability, threshold, recovery scheduling, or camera trajectory execution.
"""
import json
import os
from pathlib import Path
import numpy as np
from .motion_feedback import MotionCostFeedbackController
from .corridor_observation import corridor_samples, seen_free
from .workspace_knowledge import FreeSpacePrior, WorkspaceKnowledge


class KnowledgeFeedbackController(MotionCostFeedbackController):
    def configure_workspace(self, spec, use_prior):
        self.workspace_knowledge = WorkspaceKnowledge(FreeSpacePrior(**spec))
        self.use_known_free_prior = bool(use_prior)

    def refresh_observed_scene(self):
        log = super().refresh_observed_scene()
        p = self.policy
        cloud = np.asarray(p.world_tsdf.get_scene_cloud().points) + p.world_origin
        self.workspace_knowledge.update_observed_surface(cloud)
        log['workspace_knowledge'] = self.workspace_knowledge.describe()
        self.executor_log['workspace_knowledge'] = log['workspace_knowledge']
        return log

    def corridor_evidence(self, trajectories):
        p = self.policy
        points = corridor_samples(p, trajectories)
        intrinsic = {k:getattr(p.intrinsic,k) for k in ('fx','fy','cx','cy','width','height')}
        far_clip = getattr(p,'depth_far_clip_free',None)
        observed = seen_free(points,p.camera_frames,p.depth_frames,intrinsic,far_clip=far_clip)
        free, prior, evidence = self.workspace_knowledge.classify(points,observed,self.use_known_free_prior)
        evidence.update(knowledge_query=len(self.knowledge_queries), frame=len(p.views),
                        known_simulated_no_hit_range_m=far_clip)
        self.knowledge_queries.append(dict(points=points.copy(),observed=observed,prior=prior,
                                           accepted=free,frame=len(p.views)))
        return points[~free], evidence

    def run(self):
        self.knowledge_queries = []
        result = super().run()
        # Preserve exact decision inputs for offline evidence checks. This
        # archive is written after the search/execution timers have stopped.
        out = Path(os.environ['BASELINE_OUTPUT'])
        previous = out/'trial_records.json'
        trial = 1+(len(json.loads(previous.read_text())) if previous.exists() else 0)
        queries = self.knowledge_queries
        sizes = [len(q['points']) for q in queries]
        arrays = {k:np.concatenate([q[k] for q in queries]) if queries else
                  np.empty((0,3) if k=='points' else (0,),dtype=float if k=='points' else bool)
                  for k in ('points','observed','prior','accepted')}
        np.savez_compressed(out/f'knowledge_queries_{trial:02d}.npz',**arrays,
            offsets=np.r_[0,np.cumsum(sizes)],frames=[q['frame'] for q in queries])
        return result
