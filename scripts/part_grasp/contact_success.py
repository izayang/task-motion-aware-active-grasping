"""Shared offline part-success metric. Never imported by the online controller.

Old protocols retain their original rules. New protocols evaluate a coarse
surface region at the physical finger scale and aggregate dominant contacts.
Full source geometry is used only to audit already recorded physical contacts.
"""
import hashlib
import json
from collections import defaultdict
from pathlib import Path

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import dijkstra

REPO = Path(__file__).resolve().parents[2]
DEFAULT_PROTOCOL = REPO / 'cfg/contact_regions/evaluation.json'


def default_protocol():
    return json.loads(DEFAULT_PROTOCOL.read_text())


def describe(metric):
    if metric.get('contact_rule') == 'finger_scale_surface_region':
        return ('Stable pickup with most contact force on each finger in the requested part or its boundary neighborhood over the last 0.5 s. '
                'The neighborhood extends half a finger width along the surface without crossing thin walls. Each finger needs at least 50% of its cumulative contact force on target. '
                'Incidental contact and frame variation are allowed. Mesh distance is recorded without thresholding.')
    tolerance = metric['mapping_tolerance_m'] * 1000
    fraction = metric['minimum_force_fraction'] * 100
    text = (f'Stable pickup, with each finger in every frame of the final 0.5 s supplying at least {fraction:g}% of recorded normal force '
            f'on the requested part. Surface tolerance {tolerance:g} mm.')
    if metric.get('contact_rule') == 'allowed_surface_with_distance_slack':
        slack = metric['part_boundary_slack_m'] * 1000
        text += (f' A contact counts if its distance to the allowed surface is at most {tolerance:g} mm, and exceeds its nearest-surface '
                 f'distance by at most {slack:g} mm.')
    else:
        text += ' Use the nearest surface label.'
    return text


def primary_success(row):
    """Historical files without a registered primary metric retain old behavior."""
    return row.get('primary_part_success', row['task_success'])


class ContactSuccessEvaluator:
    def __init__(self, metric, label_loader=None):
        self.label_loader = label_loader
        self.metric = metric
        self.rule = metric.get('contact_rule', 'nearest_label')
        if self.rule not in ('nearest_label', 'allowed_surface_with_distance_slack', 'finger_scale_surface_region'):
            raise ValueError(f'Unknown contact rule: {self.rule}')
        self.labels = {}
        self.meshes = {}
        self.allowed_meshes = {}
        self.region_masks = {}
        self.surface_graphs = {}
        self.region_radius = None

    def _mesh(self, oid):
        if oid not in self.meshes:
            import trimesh
            asset = json.loads((REPO / 'data/contact_regions/simulation' / oid / 'asset.json').read_text())
            path = REPO / asset['source_obj']
            assert hashlib.sha256(path.read_bytes()).hexdigest() == asset['source_sha256']
            self.meshes[oid] = trimesh.load(path, process=False, force='mesh')
        return self.meshes[oid]

    def _region(self, oid, allowed):
        key = (oid, tuple(sorted(allowed)))
        if key not in self.region_masks:
            if self.region_radius is None:
                import trimesh
                finger = trimesh.load(REPO / self.metric['finger_mesh'], process=False, force='mesh')
                self.region_radius = float(finger.extents[self.metric['finger_width_axis']] / 2)
            if oid not in self.surface_graphs:
                mesh = self._mesh(oid).copy()
                triangles = mesh.triangles.copy()
                # Weld UV seams, retaining original face/annotation ordering.
                mesh.merge_vertices(merge_tex=True, merge_norm=True)
                assert np.allclose(triangles, mesh.triangles)
                adjacency = mesh.face_adjacency
                lengths = np.linalg.norm(mesh.triangles_center[adjacency[:, 0]] -
                                         mesh.triangles_center[adjacency[:, 1]], axis=1)
                graph = coo_matrix((np.r_[lengths, lengths],
                    (np.r_[adjacency[:, 0], adjacency[:, 1]],
                     np.r_[adjacency[:, 1], adjacency[:, 0]])), shape=(len(mesh.faces),) * 2).tocsr()
                self.surface_graphs[oid] = graph
            seeds = np.flatnonzero(np.isin(self._labels(oid), allowed))
            if not len(seeds):
                raise ValueError(f'No allowed faces for {key}')
            distances = dijkstra(self.surface_graphs[oid], directed=False, indices=seeds, min_only=True)
            self.region_masks[key] = distances <= self.region_radius
        return self.region_masks[key]

    def _labels(self, oid):
        if oid not in self.labels and self.label_loader is not None:
            self.labels[oid] = self.label_loader(oid)
        if oid not in self.labels:
            with np.load(REPO / 'data/contact_regions/annotations' / f'{oid}.npz') as data:
                self.labels[oid] = data['face_part_ids']
        return self.labels[oid]

    def _allowed_mesh(self, oid, allowed):
        key = (oid, tuple(sorted(allowed)))
        if key not in self.allowed_meshes:
            mesh = self._mesh(oid)
            labels = self._labels(oid)
            assert len(labels) == len(mesh.faces)
            faces = mesh.faces[np.isin(labels, allowed)]
            if not len(faces):
                raise ValueError(f'No allowed faces for {key}')
            import trimesh
            self.allowed_meshes[key] = trimesh.Trimesh(mesh.vertices, faces, process=False)
        return self.allowed_meshes[key]

    def audit(self, row):
        samples = row['contact_audit']['samples']
        oid, allowed = row['object_id'], row['allowed_parts']
        labels = self._labels(oid)
        nearest_allowed = np.asarray([int(labels[s['source_face']]) in allowed for s in samples], dtype=bool)
        distances = np.asarray([s['surface_distance_m'] for s in samples], dtype=float)
        allowed_distances = distances.copy()
        # Distances to the union of allowed surfaces, in ORIGINAL model coordinates.
        # Already-allowed nearest faces need no additional mesh query.
        if self.rule == 'finger_scale_surface_region':
            region = self._region(oid, allowed)
            good = np.asarray([region[s['source_face']] for s in samples], dtype=bool)
        elif self.rule == 'allowed_surface_with_distance_slack' and len(samples):
            indices = np.flatnonzero(~nearest_allowed)
            mesh = None
            if len(indices):
                mesh = self._allowed_mesh(oid, allowed)
            for i in indices:
                point = np.asarray(samples[i]['source_point'])
                import trimesh
                closest = trimesh.triangles.closest_point(
                    mesh.triangles, np.broadcast_to(point, (len(mesh.faces), 3)))
                allowed_distances[i] = np.linalg.norm(closest - point, axis=1).min()
            good = ((allowed_distances <= self.metric['mapping_tolerance_m'] + 1e-10) &
                    (allowed_distances - distances <= self.metric['part_boundary_slack_m'] + 1e-10))
        else:
            good = nearest_allowed & (distances <= self.metric['mapping_tolerance_m'])
        forces = defaultdict(lambda: [0., 0.])
        for sample, accepted in zip(samples, good):
            total = forces[(sample['step'], sample['finger'])]
            total[0] += sample['force_n']
            total[1] += sample['force_n'] if accepted else 0.
        shares = {str(f): min((target / total for (_, finger), (total, target) in forces.items()
                              if finger == f and total > 0), default=0.) for f in (9, 10)}
        aggregate = {str(f): sum(target for (_, finger), (_, target) in forces.items() if finger == f) /
                     max(sum(total for (_, finger), (total, _) in forces.items() if finger == f), 1e-20)
                     for f in (9, 10)}
        bilateral = (bool(samples) and row['contact_audit']['bilateral_every_audited_frame'] and
                     all((step, f) in forces and forces[(step, f)][0] > 0
                         for step in {s['step'] for s in samples} for f in (9, 10)))
        criterion_shares = shares
        if self.rule == 'finger_scale_surface_region':
            criterion_shares = aggregate
            bilateral = bool(samples) and all(any(finger == f and total > 0
                for (_, finger), (total, _) in forces.items()) for f in (9, 10))
        success = bool(row['physical_success'] and bilateral and
                       min(criterion_shares.values()) >= self.metric['minimum_force_fraction'])
        return dict(success=success, metric_id=self.metric.get('metric_id', 'legacy_nearest_label'),
                    target_force_fraction_min_by_finger=shares,
                    criterion_force_fraction_by_finger=criterion_shares,
                    target_force_fraction_over_window_by_finger=aggregate,
                    surface_neighborhood_radius_m=self.region_radius,
                    accepted_samples=int(good.sum()), total_samples=len(samples),
                    boundary_tolerated_samples=int(np.sum(good & ~nearest_allowed)),
                    allowed_surface_distance_max_mm=(float(allowed_distances.max() * 1000)
                        if len(samples) and self.rule != 'finger_scale_surface_region' else None),
                    visual_surface_distance_max_mm=float(distances.max() * 1000) if len(samples) else None)
