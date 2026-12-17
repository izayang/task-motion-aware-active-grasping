"""Reproducible offline labels; retired assets stay out of the active catalog.

The coordinates and manually selected cuts are asset-specific annotations,
not online grasp/view rules. Source vertices and faces are never reordered.
The compact review mesh is a derivative for display only.
"""
import hashlib
import argparse
import json
from pathlib import Path

import numpy as np
import open3d as o3d
import trimesh
from scipy.optimize import least_squares
from scipy.spatial import cKDTree
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components

ROOT = Path(__file__).resolve().parents[2]
DATA = ROOT / "data/contact_regions"


def task(key, name, parts, note):
    return dict(id=key, name=name, allowed_parts=parts, note=note,
                contact_rule="both_finger_contacts_in_allowed_union")


SPECS = {
    "040_large_marker": dict(name="Large marker", parts={1:"Marker body",2:"Marker cap"},
        source_obj="data/contact_regions/candidates/040_large_marker/040_large_marker/google_16k/textured.obj",
        source="YCB · CC BY 4.0", source_url="https://ycb-benchmarks.s3.amazonaws.com/index.html",
        tasks=[task("body","Marker body only",[1],"Grasp the white barrel, including the printed area. Exclude the black cap."),
               task("cap","Marker cap only",[2],"Grasp the black cap. The capped marker is a single rigid body. The task tests pickup without cap removal.")]),
    "025_mug": dict(name="Mug", parts={1:"Mug handle", 2:"Mug body"},
        tasks=[task("handle", "Mug handle", [1], "Both fingers must primarily contact the handle. Exclude the body. Any approach direction is allowed."),
               task("body", "Mug body", [2], "The inner and outer walls, rim and base are allowed. Exclude the handle. The fingers need not straddle the wall. Any approach direction is allowed.")]),
    "043_phillips_screwdriver": dict(name="Screwdriver", parts={1:"Handle", 2:"Metal shaft", 3:"Phillips tip"},
        tasks=[task("handle", "Handle only", [1], "Grasp the plastic or rubber handle."),
               task("metal", "Metal shaft and tip", [2,3], "The metal shaft and tip are allowed. Exclude the handle.")]),
    "048_hammer": dict(name="Hammer", parts={1:"Wooden handle", 2:"Metal head"},
        tasks=[task("handle", "Wooden handle only", [1], "Grasp the wooden handle."),
               task("head", "Hammer head only", [2], "The metal head includes the striking face and claw.")]),
    "033_spatula": dict(name="Spatula", parts={1:"Handle", 2:"Stem", 3:"Blade"},
        tasks=[task("handle", "Handle only", [1], "Only the handgrip is allowed. Exclude the stem."),
               task("paddle", "Blade only", [3], "Only the wide blade is allowed."),
               task("handle_stem", "Handle and stem", [1,2], "The handle and stem are allowed. Exclude the blade.")]),
    "polyhaven_wooden_spoon": dict(name="Wooden spoon", parts={1:"Spoon handle", 3:"Spoon bowl"},
        source_obj="data/contact_regions/prepared/polyhaven_wooden_spoon/geometry.obj",
        source="Poly Haven · Ronnie Barter · CC0", source_url="https://polyhaven.com/a/wooden_spoon",
        tasks=[task("handle", "Spoon handle only", [1], "The handle includes the neck and joint. Exclude the bowl."),
               task("bowl", "Spoon bowl only", [3], "Either side of the bowl is allowed. The original bowl boundary is unchanged.")]),
    "006_mustard_bottle": dict(name="Bottle", parts={1:"Bottle body", 2:"Cap and nozzle"},
        tasks=[task("body", "Bottle body only", [1], "The body and shoulder are allowed. Exclude the cap."),
               task("cap", "Cap and nozzle only", [2], "Contact the upper cap or nozzle.")]),
}


def axial_frame(mesh):
    c, w = mesh.triangles_center[:, :2], mesh.area_faces
    origin = np.average(c, axis=0, weights=w)
    cov = ((c-origin)*w[:, None]).T @ (c-origin) / w.sum()
    _, axes = np.linalg.eigh(cov)
    axis = axes[:, -1]
    if axis[0] < 0:
        axis = -axis
    return origin, axis


def annotate(mesh, object_id):
    c, n = mesh.triangles_center, mesh.face_normals
    labels = np.ones(len(c), dtype=np.uint8)
    origin, axis = axial_frame(mesh)
    a = (c[:, :2]-origin) @ axis
    params = dict(axial_origin_xy=origin.tolist(), axial_unit_xy=axis.tolist())
    if object_id == "040_large_marker":
        labels[c[:,1]>.024] = 2
        params.update(cap_boundary_y_m=.024,annotation_revision=1,
                      note="Manual offline cut at the visible barrel/cap seam; original geometry and scale retained")
    elif object_id == "043_phillips_screwdriver":
        labels[a < -.045] = 2
        labels[a < -.132] = 3
        params.update(handle_boundary_m=-.045, tip_boundary_m=-.132)
    elif object_id == "048_hammer":
        b = (c[:, :2]-origin) @ np.array([-axis[1], axis[0]])
        labels[(a < -.086)|((a < -.055)&(abs(b)>.018))] = 2
        params.update(head_boundary_m=-.086, claw_extension_axial_max_m=-.055,
                      claw_extension_cross_min_m=.018)
    elif object_id == "033_spatula":
        labels[a > -.070] = 2
        labels[a > .022] = 3
        params.update(handle_boundary_m=-.070, paddle_boundary_m=.022)
    elif object_id == "polyhaven_wooden_spoon":
        labels[c[:, 1] < .030] = 3
        params.update(annotation_axis="prepared Z-up mesh Y", annotation_revision=2,
                      bowl_boundary_y_m=.030,
                      handle_semantics="Every face outside the bowl; former handle and neck merged into part 1",
                      note="User requested two regions on 2026-11-18. Bowl faces and source geometry unchanged; part 2 retired.")
    elif object_id == "006_mustard_bottle":
        labels[c[:, 2] > .150] = 2
        params.update(cap_base_z_m=.150)
    elif object_id == "025_mug":
        # Fit the vessel wall away from the handle. The fitted radius is only
        # used to author these offline face labels, never supplied as geometry.
        initial = np.array([-.024, .017, .032, .10])
        radial = c[:, :2]-initial[:2]
        dot = np.sum(n[:, :2]*radial, axis=1)
        fit_ids = (c[:, 0]<-.005)&(c[:, 2]>.012)&(c[:, 2]<.069)&(dot>.015)&(abs(n[:, 2])<.45)
        sample = c[fit_ids]
        def residual(p):
            return np.linalg.norm(sample[:, :2]-p[:2], axis=1)-(p[2]+p[3]*sample[:, 2])
        fit = least_squares(residual, initial, loss="soft_l1", f_scale=.001).x
        radial = c[:, :2]-fit[:2]
        radius = np.linalg.norm(radial, axis=1)
        wall_radius = fit[2]+fit[3]*c[:, 2]
        facing = np.sum(n[:, :2]*radial, axis=1)/np.maximum(radius, 1e-9)
        # Remove the rim, then separate inner/outer surfaces by connectivity.
        # This is only used to preserve the existing handle boundary.
        # Welding UV seams is essential: texture islands are not part borders.
        welded = mesh.copy()
        welded.merge_vertices(merge_tex=True, merge_norm=True)
        adjacency = welded.face_adjacency
        below_rim = c[:, 2] <= .0765
        edges = adjacency[below_rim[adjacency].all(axis=1)]
        graph = coo_matrix((np.ones(len(edges)), (edges[:, 0], edges[:, 1])), shape=(len(c), len(c)))
        _, components = connected_components(graph, directed=False)
        interior = np.zeros(len(c), dtype=bool)
        for component in np.flatnonzero(np.bincount(components)>100):
            ids = components == component
            if np.average(facing[ids], weights=mesh.area_faces[ids]) < -.10:
                interior |= ids
        handle = (~interior)&(c[:, 0]>fit[0]+.026)&(radius>wall_radius+.001)&(c[:, 2]<.071)&(c[:, 2]>.011)
        labels[:] = np.where(handle, 1, 2)
        params.update(vessel_fit_cx_cy_radius_slope=fit.tolist(), rim_z_m=.0765,
                      inner_surface_method="connected surface after removing rim and welding UV seams",
                      annotation_revision=3,
                      body_semantics="Every non-handle face: outer/inner walls, rim and outer/inner bottom",
                      handle_boundary_changed=False,
                      note="User requested two cup tasks on 2026-11-23: handle and body. Former parts 2/3/5/6 merge into part 2; body_inner task retired.")
    return labels, params


def compact_preview(mesh, labels, spec, object_id):
    # Simplify each part independently so display does not smear semantic
    # boundaries. Canonical annotations remain on all source faces.
    vertices, faces, normals, part_ids, source_ids = [], [], [], [], []
    count = 0
    budget = 2800 if object_id == "025_mug" else 1800
    for part in spec['parts']:
        ids = np.flatnonzero(labels == part)
        if not len(ids):
            raise ValueError((object_id, part, "empty part"))
        sub = mesh.submesh([ids], append=True, repair=False)
        obj = o3d.geometry.TriangleMesh(o3d.utility.Vector3dVector(sub.vertices),
                                      o3d.utility.Vector3iVector(sub.faces))
        obj.remove_duplicated_vertices()
        if object_id != "polyhaven_wooden_spoon":
            obj = obj.simplify_quadric_decimation(max(90, int(budget*len(ids)/len(labels))), boundary_weight=10.)
        obj.compute_vertex_normals()
        v, f = np.asarray(obj.vertices), np.asarray(obj.triangles)
        mapping = ids[cKDTree(mesh.triangles_center[ids]).query(v[f].mean(axis=1))[1]]
        vertices.extend(v.tolist()); normals.extend(np.asarray(obj.vertex_normals).tolist())
        faces.extend((f+count).tolist()); part_ids.extend([part]*len(f)); source_ids.extend(mapping.tolist())
        count += len(v)
    vertices = np.asarray(vertices)
    origin, axis = axial_frame(mesh)
    matrix = np.eye(3)
    if object_id not in ("025_mug", "006_mustard_bottle"):
        matrix[:2, :2] = np.array([axis, [-axis[1], axis[0]]])
    vertices = vertices @ matrix.T
    center = (vertices.min(0)+vertices.max(0))/2
    extent = np.ptp(vertices, axis=0).max()
    vertices = (vertices-center)/extent*1.7
    normals = np.asarray(normals) @ matrix.T
    return dict(id=object_id, name=spec['name'], parts=spec['parts'], tasks=spec['tasks'],
                vertices=np.round(vertices, 5).ravel().tolist(), faces=np.asarray(faces).ravel().tolist(),
                normals=np.round(normals, 4).ravel().tolist(), labels=part_ids, source_faces=source_ids,
                dimensions_mm=np.round(mesh.extents*1000, 1).tolist(),
                source_face_count=len(mesh.faces), preview_face_count=len(faces),
                source=spec.get('source', "YCB · CC BY 4.0"), status="Pending review")


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--objects',nargs='+',choices=list(SPECS))
    args=parser.parse_args()
    output = DATA / "annotations"
    output.mkdir(parents=True, exist_ok=True)
    decisions = json.loads((DATA / 'review_decisions.json').read_text())
    accepted = set(decisions.get('accepted_by_user', []))
    excluded = set(decisions.get('excluded_from_active_scope', {}))
    previews, records = [], []
    if args.objects:
        previous_order=[x['object_id'] for x in json.loads((DATA/'catalog.json').read_text())['objects']]
        records=[x for x in json.loads((DATA/'catalog.json').read_text())['objects']
                 if x['object_id'] not in args.objects and x['object_id'] not in excluded]
        previews=[x for x in json.loads((DATA/'review/meshes.json').read_text())['objects']
                  if x['id'] not in args.objects and x['id'] not in excluded]
    for object_id, spec in SPECS.items():
        if args.objects and object_id not in args.objects:continue
        if object_id in excluded:
            continue
        path = ROOT / spec['source_obj'] if 'source_obj' in spec else DATA / "raw" / object_id / "textured.obj"
        mesh = trimesh.load(path, force="mesh", process=False)
        labels, params = annotate(mesh, object_id)
        digest = hashlib.sha256(path.read_bytes()).hexdigest()
        np.savez_compressed(output / f"{object_id}.npz", face_part_ids=labels)
        record = dict(schema_version=1, object_id=object_id, name=spec['name'],
            status="accepted_by_user" if object_id in accepted else "draft_pending_user_review",
            source_obj=str(path.relative_to(ROOT)),
            source=spec.get('source', 'YCB · CC BY 4.0'),
            source_url=spec.get('source_url', 'https://ycb-benchmarks.s3.amazonaws.com/index.html'),
            source_obj_sha256=digest, vertex_count=len(mesh.vertices), face_count=len(mesh.faces),
            units="metres", labels_file=f"{object_id}.npz", parts=spec['parts'], tasks=spec['tasks'],
            annotation_parameters=params,
            counts={str(k): int((labels==k).sum()) for k in spec['parts']},
            area_m2={str(k): float(mesh.area_faces[labels==k].sum()) for k in spec['parts']},
            pose_estimation=False, annotation_scope="offline_full_mesh_only",
            online_contract="Renderer exposes first visible surface labels only; occluded labels, full mesh, and object pose are not online policy inputs.")
        (output / f"{object_id}.json").write_text(json.dumps(record, ensure_ascii=False, indent=2)+"\n")
        records.append(record)
        preview = compact_preview(mesh, labels, spec, object_id)
        preview['status'] = 'Reviewed' if object_id in accepted else 'Replacement model · Pending review'
        previews.append(preview)
        print(object_id, record['counts'], flush=True)
    if args.objects:
        order={oid:i for i,oid in enumerate(previous_order)}
        records.sort(key=lambda x: order.get(x['object_id'],len(order)))
        previews.sort(key=lambda x: order.get(x['id'],len(order)))
    (DATA / "catalog.json").write_text(json.dumps(dict(schema_version=1, objects=records), ensure_ascii=False, indent=2)+"\n")
    (DATA / "review/meshes.json").write_text(json.dumps(dict(objects=previews), ensure_ascii=False, separators=(',', ':')))


if __name__ == '__main__':
    main()
