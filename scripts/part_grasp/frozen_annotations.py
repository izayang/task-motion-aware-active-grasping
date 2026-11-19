"""Read the labels registered with a batch, never silently use newer labels."""
import hashlib
import io
import json
import zipfile
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parents[2]


class FrozenAnnotations:
    def __init__(self, batch):
        self.batch = Path(batch)
        path = self.batch / 'protocol.json'
        self.hashes = json.loads(path.read_text()).get('source_sha256', {}) if path.exists() else {}
        self.archive = self.batch / 'registered_source.zip'
        self.cache = {}

    def read(self, name):
        expected = self.hashes.get(name)
        if self.archive.exists():
            with zipfile.ZipFile(self.archive) as archive:
                try:
                    content = archive.read(name)
                except KeyError:
                    content = (ROOT / name).read_bytes()
        else:
            content = (ROOT / name).read_bytes()
        if expected is not None:
            assert hashlib.sha256(content).hexdigest() == expected, (
                'Annotation changed since registration; original snapshot required', name)
        return content

    def get(self, object_id):
        if object_id not in self.cache:
            prefix = f'data/contact_regions/annotations/{object_id}'
            annotation = json.loads(self.read(prefix + '.json'))
            with np.load(io.BytesIO(self.read(prefix + '.npz'))) as data:
                labels = data['face_part_ids'].copy()
            self.cache[object_id] = annotation, labels
        return self.cache[object_id]

    def labels(self, object_id):
        return self.get(object_id)[1]
