"""Coarse part semantics: tolerate boundaries, preserve clearly different parts."""
import copy
import sys
import unittest
from pathlib import Path
import numpy as np
import trimesh
sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts/part_grasp'))
from contact_success import ContactSuccessEvaluator, default_protocol


class ContactSuccessTest(unittest.TestCase):
    def setUp(self):
        self.e = ContactSuccessEvaluator(default_protocol())
        xs = np.linspace(-.05, .05, 51)
        vertices = [[x, y, 0] for x in xs for y in (0., .002)]
        faces = []
        for i in range(50):
            a = i * 2
            faces.extend([[a, a+2, a+1], [a+1, a+2, a+3]])
        self.mesh = trimesh.Trimesh(vertices, faces, process=False)
        self.e.meshes['fixture'] = self.mesh
        self.e.labels['fixture'] = np.where(self.mesh.triangles_center[:, 0] < 0, 1, 2)

    def row(self, x, visual_distance=0.):
        face = int(np.argmin(abs(self.mesh.triangles_center[:, 0] - x)))
        return dict(object_id='fixture', allowed_parts=[1], physical_success=True,
                    contact_audit=dict(bilateral_every_audited_frame=True,
                        samples=[dict(step=step, finger=finger, force_n=10., source_face=face,
                                      surface_distance_m=visual_distance,
                                      source_point=self.mesh.triangles_center[face].tolist())
                                 for step in range(30) for finger in (9, 10)]))

    def test_several_mm_boundary_offsets_are_not_separate_failures(self):
        for x in (.001, .003, .006):
            self.assertTrue(self.e.audit(self.row(x))['success'])

    def test_main_contacts_on_another_part_fail(self):
        self.assertFalse(self.e.audit(self.row(.035))['success'])

    def test_mapping_distance_is_diagnostic_only(self):
        row = self.row(-.02, visual_distance=.015)
        result = self.e.audit(row)
        self.assertTrue(result['success'])
        self.assertEqual(result['visual_surface_distance_max_mm'], 15.)

    def test_incidental_contact_and_one_bad_frame_are_permitted(self):
        row = self.row(-.02)
        row['contact_audit']['samples'][-1] = self.row(.035)['contact_audit']['samples'][-1]
        self.assertTrue(self.e.audit(row)['success'])
        # One finger mainly clamps the other part: no averaging over both fingers.
        wrong = self.row(.035)['contact_audit']['samples']
        for i in range(1, 42, 2):
            row['contact_audit']['samples'][i] = wrong[i]
        self.assertFalse(self.e.audit(row)['success'])

    def test_physical_pickup_and_two_fingers_still_required(self):
        row = self.row(-.02)
        row['physical_success'] = False
        self.assertFalse(self.e.audit(row)['success'])
        row = self.row(-.02)
        row['contact_audit']['samples'] = [s for s in row['contact_audit']['samples'] if s['finger'] == 9]
        self.assertFalse(self.e.audit(row)['success'])

    def test_surface_neighborhood_does_not_jump_to_disconnected_thin_surface(self):
        original = self.mesh.copy()
        other = original.copy();other.vertices[:, 2] += .001
        self.e.meshes['fixture'] = trimesh.util.concatenate([original, other])
        self.e.labels['fixture'] = np.r_[np.ones(len(original.faces), int), np.full(len(other.faces), 2)]
        row = self.row(-.02)
        for sample in row['contact_audit']['samples']:
            sample['source_face'] += len(original.faces)
        self.assertFalse(self.e.audit(row)['success'])

    def test_legacy_protocol_is_not_silently_reinterpreted(self):
        e = ContactSuccessEvaluator(dict(mapping_tolerance_m=.005, minimum_force_fraction=.8))
        e.labels = self.e.labels
        self.assertFalse(e.audit(self.row(.003))['success'])
        self.assertFalse(e.audit(self.row(-.02, .006))['success'])


if __name__ == '__main__':
    unittest.main()
