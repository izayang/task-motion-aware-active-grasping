"""A label revision must not change historical evaluation inputs."""
import hashlib
import io
import json
from pathlib import Path
import sys
import tempfile
import unittest
from unittest.mock import patch
import zipfile
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts/part_grasp'))
import frozen_annotations


class FrozenAnnotationTests(unittest.TestCase):
    def fixture(self, root, archive=True):
        prefix = 'data/contact_regions/annotations/spoon'
        old = io.BytesIO()
        np.savez_compressed(old, face_part_ids=np.array([1, 2, 3], dtype=np.uint8))
        files = {prefix + '.json': json.dumps({'parts': {'1': 'handle', '2': 'neck', '3': 'bowl'}}).encode(),
                 prefix + '.npz': old.getvalue()}
        batch = root / 'batch'; batch.mkdir()
        (batch / 'protocol.json').write_text(json.dumps({'source_sha256': {
            k: hashlib.sha256(v).hexdigest() for k, v in files.items()}}))
        if archive:
            with zipfile.ZipFile(batch / 'registered_source.zip', 'w') as z:
                for name, data in files.items(): z.writestr(name, data)
        for name, data in files.items():
            path = root / name; path.parent.mkdir(parents=True, exist_ok=True); path.write_bytes(data)
        np.savez_compressed(root / (prefix + '.npz'), face_part_ids=np.array([1, 1, 3], dtype=np.uint8))
        return batch

    def test_registered_labels_survive_live_revision(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory); batch = self.fixture(root)
            with patch.object(frozen_annotations, 'ROOT', root):
                np.testing.assert_array_equal(frozen_annotations.FrozenAnnotations(batch).labels('spoon'), [1, 2, 3])

    def test_missing_snapshot_cannot_silently_accept_changed_labels(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory); batch = self.fixture(root, archive=False)
            with patch.object(frozen_annotations, 'ROOT', root), self.assertRaises(AssertionError):
                frozen_annotations.FrozenAnnotations(batch).labels('spoon')


if __name__ == '__main__': unittest.main()
