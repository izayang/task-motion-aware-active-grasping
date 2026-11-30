from active_grasp.corridor_observation import corridor_view_gains
def camera_intrinsics(policy):
    return {k:getattr(policy.intrinsic, k) for k in ('fx','fy','cx','cy','width','height')}
