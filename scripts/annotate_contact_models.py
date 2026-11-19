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

ROOT = Path(__file__).resolve().parents[1]
DATA = ROOT / "data/contact_regions"


def task(key, name, parts, note):
    return dict(id=key, name=name, allowed_parts=parts, note=note,
                contact_rule="both_finger_contacts_in_allowed_union")


SPECS = {
    "040_large_marker": dict(name="粗记号笔", parts={1:"笔身",2:"笔帽"},
        source_obj="data/contact_regions/candidates/040_large_marker/040_large_marker/google_16k/textured.obj",
        source="YCB · CC BY 4.0", source_url="https://ycb-benchmarks.s3.amazonaws.com/index.html",
        tasks=[task("body","仅笔身",[1],"夹持白色笔身及其印刷区域，不包含黑色笔帽"),
               task("cap","仅笔帽",[2],"夹持黑色笔帽；当前模型是盖帽刚体，仅测试拾取，不测试拔帽")]),
    "025_mug": dict(name="杯子", parts={1:"杯柄", 2:"杯身外壁", 3:"杯子内壁", 5:"杯底外侧", 6:"杯底内侧"},
        tasks=[task("handle", "仅杯柄", [1], "两指接触杯柄，杯身不在允许区域内"),
               task("body", "仅杯身外壁", [2], "允许外壁及杯口外侧，不包含杯柄和内壁"),
               task("body_inner", "杯身外壁＋内壁", [2,3], "包含整个杯口；两指可分别接触内、外壁，不要求每个所选部件都被接触")]),
    "043_phillips_screwdriver": dict(name="螺丝刀", parts={1:"握柄", 2:"金属杆", 3:"十字刀头"},
        tasks=[task("handle", "仅握柄", [1], "夹持塑料／橡胶握柄"),
               task("metal", "握柄以外的金属部分", [2,3], "允许金属长杆与刀头，不包含握柄")]),
    "048_hammer": dict(name="锤子", parts={1:"木柄", 2:"金属锤头"},
        tasks=[task("handle", "仅木柄", [1], "夹持木质柄部"),
               task("head", "仅锤头", [2], "允许金属锤头，包含锤面与拔钉爪")]),
    "033_spatula": dict(name="锅铲", parts={1:"握柄", 2:"连接杆", 3:"铲面"},
        tasks=[task("handle", "仅握柄", [1], "只允许手握的柄部，不包含连接杆"),
               task("paddle", "仅铲面", [3], "只允许宽铲面"),
               task("handle_stem", "握柄＋连接杆", [1,2], "允许柄部与连接杆，不包含宽铲面")]),
    "polyhaven_wooden_spoon": dict(name="木勺（替换模型）", parts={1:"勺柄", 3:"勺头"},
        source_obj="data/contact_regions/prepared/polyhaven_wooden_spoon/geometry.obj",
        source="Poly Haven · Ronnie Barter · CC0", source_url="https://polyhaven.com/a/wooden_spoon",
        tasks=[task("handle", "仅勺柄", [1], "勺头以外的全部区域，包含原握柄、颈部及连接处"),
               task("bowl", "仅勺头", [3], "允许勺头正反两面；勺头边界保持原标注")]),
    "006_mustard_bottle": dict(name="瓶子", parts={1:"瓶身", 2:"瓶盖／出料嘴"},
        tasks=[task("body", "仅瓶身", [1], "允许瓶身和肩部，不包含瓶盖"),
               task("cap", "仅瓶盖／出料嘴", [2], "允许上部瓶盖与出料嘴")]),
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
        labels[:] = 2
        labels[(c[:, 2]<.004)&(n[:, 2]<.2)] = 5
        labels[c[:, 2]>.0765] = 4
        # Remove the rim, then separate inner/outer surfaces by connectivity.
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
        labels[interior] = 3
        labels[interior&(c[:, 2]<.010)&(n[:, 2]>.45)] = 6
        handle = (~interior)&(c[:, 0]>fit[0]+.026)&(radius>wall_radius+.001)&(c[:, 2]<.071)&(c[:, 2]>.011)
        labels[handle] = 1
        # User-requested coarse semantic regions: the rim is not a separate
        # task part. Extend the adjacent inner/outer wall labels across it.
        rim_ids = np.flatnonzero(labels == 4)
        outer_ids = np.flatnonzero((labels == 2) & (c[:, 2] > .060))
        inner_ids = np.flatnonzero((labels == 3) & (c[:, 2] > .060))
        outer_distance = cKDTree(c[outer_ids]).query(c[rim_ids])[0]
        inner_distance = cKDTree(c[inner_ids]).query(c[rim_ids])[0]
        labels[rim_ids] = np.where(outer_distance <= inner_distance, 2, 3)
        params.update(vessel_fit_cx_cy_radius_slope=fit.tolist(), rim_z_m=.0765,
                      inner_surface_method="connected surface after removing rim and welding UV seams",
                      annotation_revision=2,
                      rim_semantics="rim faces inherit nearest adjacent upper outer/inner wall label; no separate rim part",
                      rim_merged_faces=int(len(rim_ids)),
                      note="User simplified cup rim into inner/outer walls on 2026-11-17; other face labels unchanged")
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
                source=spec.get('source', "YCB · CC BY 4.0"), status="待检查")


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
        preview['status'] = '标注已检查' if object_id in accepted else '替换模型 · 待检查'
        previews.append(preview)
        print(object_id, record['counts'], flush=True)
    (DATA / "catalog.json").write_text(json.dumps(dict(schema_version=1, objects=records), ensure_ascii=False, indent=2)+"\n")
    (DATA / "review/meshes.json").write_text(json.dumps(dict(objects=previews), ensure_ascii=False, separators=(',', ':')))


if __name__ == '__main__':
    main()
