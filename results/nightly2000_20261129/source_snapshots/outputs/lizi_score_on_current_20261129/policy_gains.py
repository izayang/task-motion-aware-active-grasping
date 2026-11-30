import numpy as np
from .fast_raycast import rear_gains
from active_grasp.task_contact_score import combine_information
def regional_gains(self, views, shadow_weights=None):
        allowed = self.part_map.allowed_points(self.region_task)
        sigma = .025
        if getattr(self, 'information_mode', None) == 'focused':
            from .focused_contact import observed_part_scale
            sigma = observed_part_scale(allowed, self.tsdf.voxel_size)
        geometry, regional, shadow = rear_gains(self, views, allowed, sigma, shadow_weights)
        combined=combine_information(geometry,regional,.8)
        self.weighted=self.part_scoring
        return geometry,combined,dict(method='observed_part_region_information',
            task=self.region_task.name,approach=self.task,allowed_parts=list(self.region_task.allowed_parts),
            observed_allowed_points=len(allowed),region_sigma_m=sigma,task_weight=.8,
            geometry_weight=.2,region_gains=regional.tolist(),combined_scores=combined.tolist(),
            fallback='geometry_until_part_becomes_visible' if not len(allowed) else None,
            no_hidden_labels=True, **({'shadow_gains':shadow.tolist()} if shadow_weights is not None else {}))

def focused_gains(self,views,geometry,regional,field,tracks=None):
        from .focused_contact import focused_utilities,combine_focused
        if tracks is None:
            tracks = [r for r in self.memory.records if r['evidence']['compatible']]
        tracks = sorted(tracks, key=lambda r:-r['priority'])
        if getattr(self,'view_action_feedback',False):
            from .action_view import sensing_tracks
            tracks,field['action_reference_filter']=sensing_tracks(self,tracks)
        tracks=tracks[:12]
        if not tracks:
            field['contact_fallback']='no_observed_contact_hypothesis'
            return geometry,regional,field
        cloud=np.asarray(self.world_tsdf.get_scene_cloud().voxel_down_sample(.01).points)+self.world_origin
        intr={k:getattr(self.intrinsic,k) for k in ('fx','fy','cx','cy','width','height')}
        gain,metadata,self.focused_context=focused_utilities(tracks,[v.as_matrix() for v in views],
            cloud,self.part_map.points,self.camera_frames,self.depth_frames,intr,
            reuse_view_evidence=getattr(self,'reuse_view_evidence',False))
        combined=combine_focused(geometry,field['region_gains'],gain)
        field.update(method='observed_scale_and_weak_contact_evidence',contact_gains=gain.tolist(),
            contact_field=metadata,contact_fraction_of_task=.5,combined_scores=combined.tolist(),
            no_imagined_geometry=True)
        return geometry,combined,field
