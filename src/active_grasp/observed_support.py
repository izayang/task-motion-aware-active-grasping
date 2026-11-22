"""Finite support prism inferred from observed points, never simulator geometry.

Assumes one near-horizontal planar support near the supplied target-box base.
Fills the convex footprint between observed support points, with one-voxel
boundary padding; does not extrapolate to an infinite plane or volume boundary.
"""
import numpy as np
from scipy.spatial import ConvexHull, QhullError
import trimesh


def support_mesh_with_padding(fit, top_padding):
    """Change only the top surface of the fitted prism."""
    vertices = np.array(fit['vertices'], dtype=float)
    plane = np.asarray(fit['plane_z_coefficients'])
    fitted_z = vertices[:, :2] @ plane[:2] + plane[2]
    top = np.isclose(vertices[:, 2] - fitted_z, fit['top_padding_m'])
    vertices[top, 2] = fitted_z[top] + top_padding
    hull = ConvexHull(vertices)
    mesh = trimesh.Trimesh(vertices=vertices, faces=hull.simplices, process=False)
    return mesh, dict(fit, top_padding_m=top_padding, vertices=vertices.tolist(),
                      hull_equations=hull.equations.tolist())


def support_measurement_mask(depth,points,base_z,max_depth=.99):
    """Reject the configured RGB-D camera's 1m far-clipping/no-return pixels."""
    depth=np.asarray(depth).ravel()
    return (depth>0)&(depth<max_depth)&np.isfinite(depth)&np.isfinite(points).all(axis=1)&(np.abs(points[:,2]-base_z)<=.03)


def observed_support(points, base_z, band=.03, residual=.0045,
                     top_padding=.003, thickness=.025, min_points=80, xy_padding=.0075):
    points = np.asarray(points, dtype=float)
    points = points[np.isfinite(points).all(axis=1)]
    near = points[np.abs(points[:, 2] - base_z) <= band]
    log = dict(source='observed_depth_surface_without_tsdf_crop', assumption='near-horizontal planar support',
               band_m=band, residual_m=residual, top_padding_m=top_padding,
               thickness_m=thickness, xy_padding_m=xy_padding,
               nearby_points=len(near), available=False)
    if len(near) < min_points:
        return None, dict(log, reason='insufficient_support_observations')
    # Modal height rejects small object-base patches in the same vertical band.
    bins = np.arange(base_z-band, base_z+band+.0025, .0025)
    counts, edges = np.histogram(near[:, 2], bins)
    peak = (edges[np.argmax(counts)] + edges[np.argmax(counts)+1])/2
    selected = np.abs(near[:, 2]-peak) <= residual
    for _ in range(3):
        if selected.sum() < min_points:
            return None, dict(log, reason='insufficient_plane_inliers')
        fit = near[selected]
        plane = np.linalg.lstsq(np.c_[fit[:, :2], np.ones(len(fit))], fit[:, 2], rcond=None)[0]
        selected = np.abs(near[:, 2] - np.c_[near[:, :2], np.ones(len(near))] @ plane) <= residual
    fit = near[selected]
    if len(fit) < min_points or np.linalg.norm(plane[:2]) > np.tan(np.deg2rad(5)):
        return None, dict(log, reason='unsupported_plane_orientation_or_inliers')
    if np.any(np.ptp(fit[:, :2], axis=0) < .06):
        return None, dict(log, reason='insufficient_spatial_extent')
    try:
        footprint = ConvexHull(fit[:, :2])
        xy = fit[footprint.vertices, :2]
        # One surface voxel of lateral uncertainty, independent of object/scene.
        padded=(xy[:,None,:]+xy_padding*np.array([[-1,-1],[-1,1],[1,-1],[1,1]])).reshape(-1,2)
        footprint=ConvexHull(padded)
        xy=padded[footprint.vertices]
        z = np.c_[xy, np.ones(len(xy))] @ plane
        vertices = np.r_[np.c_[xy, z+top_padding], np.c_[xy, z-thickness]]
        hull = ConvexHull(vertices)
    except QhullError:
        return None, dict(log, reason='degenerate_support_footprint')
    mesh = trimesh.Trimesh(vertices=vertices, faces=hull.simplices, process=False)
    log.update(available=True, reason=None, inlier_points=len(fit),
               plane_z_coefficients=plane.tolist(), footprint_xy=xy.tolist(),
               hull_equations=hull.equations.tolist(), vertices=vertices.tolist(),
               footprint_area_m2=float(footprint.volume),
               max_inlier_residual_m=float(np.max(np.abs(fit[:, 2]-np.c_[fit[:, :2],np.ones(len(fit))]@plane))))
    return mesh, log
