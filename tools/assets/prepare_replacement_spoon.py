"""Convert the downloaded glTF to a metre/Z-up OBJ without changing shape."""
import hashlib
import json
from pathlib import Path

import numpy as np
import trimesh

ROOT = Path(__file__).resolve().parents[2]


def main():
    source = ROOT / 'data/contact_regions/raw/polyhaven_wooden_spoon/wooden_spoon_1k.gltf'
    scene = trimesh.load(source, process=False)
    mesh = scene.to_geometry()
    transform = np.array([[1, 0, 0, 0], [0, 0, -1, 0], [0, 1, 0, 0], [0, 0, 0, 1.]])
    mesh.apply_transform(transform)
    canonical = trimesh.Trimesh(vertices=mesh.vertices, faces=mesh.faces, process=False)
    welded = canonical.copy()
    welded.merge_vertices()
    assert welded.is_watertight and welded.is_winding_consistent
    assert len(welded.split()) == 1 and welded.volume > 0
    destination = ROOT / 'data/contact_regions/prepared/polyhaven_wooden_spoon'
    destination.mkdir(parents=True, exist_ok=True)
    canonical.export(destination / 'geometry.obj')
    record = dict(source=str(source.relative_to(ROOT)),
                  source_sha256=hashlib.sha256(source.read_bytes()).hexdigest(),
                  units='metres', source_to_z_up=transform.tolist(), scale_factor=1.0,
                  scene_transforms_baked=True, geometry_changed=False,
                  face_count=len(mesh.faces), dimensions_mm=(mesh.extents * 1000).tolist(),
                  watertight_after_welding_uv_seams=True, connected_components=1)
    (destination / 'conversion.json').write_text(json.dumps(record, indent=2) + '\n')
    print(json.dumps(record, indent=2))


if __name__ == '__main__':
    main()
