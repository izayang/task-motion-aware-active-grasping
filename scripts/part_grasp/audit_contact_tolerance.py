"""Offline contact-metric sensitivity; does not change published trial results.

Distances and force fractions below diagnose an evaluator, not a new controller.
The 5 mm and force-share variants are post-hoc sensitivity settings, not calibrated
acceptance criteria. Full geometry is used only after recorded execution.
"""
import argparse
import hashlib
import json
from collections import defaultdict
from pathlib import Path

import numpy as np
import pybullet as p
import trimesh

REPO = Path(__file__).resolve().parents[2]
DATA = REPO / "data/contact_regions"


def sha(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def nearest(triangles, points):
    result = []
    for point in points:
        surface = trimesh.triangles.closest_point(
            triangles, np.broadcast_to(point, (len(triangles), 3)))
        distances = np.linalg.norm(surface - point, axis=1)
        index = int(distances.argmin())
        result.append((index, float(distances[index]), surface[index]))
    return result


def range_mm(values):
    return [float(min(values) * 1000), float(max(values) * 1000)] if values else None


def evaluate(row, labels, tolerance, minimum_share=None):
    samples = row["contact_audit"]["samples"]
    if not (row["physical_success"] and samples and
            row["contact_audit"]["bilateral_every_audited_frame"]):
        return False
    allowed = set(row["allowed_parts"])
    known_allowed = [s["surface_distance_m"] <= tolerance and
                     int(labels[s["source_face"]]) in allowed for s in samples]
    if minimum_share is None:
        return all(known_allowed)
    # Each finger must satisfy the fraction at EVERY audited frame, not merely
    # after pooling two fingers or averaging away a transient wrong contact.
    forces = defaultdict(lambda: [0.0, 0.0])
    for s, good in zip(samples, known_allowed):
        pair = forces[(s["step"], s["finger"])]
        pair[0] += s["force_n"]
        pair[1] += s["force_n"] if good else 0.0
    return all(total > 0 and good / total >= minimum_share
               for total, good in forces.values())


def detail(row, labels):
    oid = row["object_id"]
    asset_path = DATA / "simulation" / oid / "asset.json"
    asset = json.loads(asset_path.read_text())
    visual_path = REPO / asset["source_obj"]
    collision_path = asset_path.parent / "collision.obj"
    assert sha(visual_path) == asset["source_sha256"]
    assert sha(collision_path) == asset["collision_sha256"]
    visual = trimesh.load(visual_path, process=False, force="mesh")
    collision = trimesh.load(collision_path, process=False, force="mesh")
    samples = row["contact_audit"]["samples"]
    points = np.asarray([s["source_point"] for s in samples])
    visual_nearest = nearest(visual.triangles, points)
    assert np.allclose([x[1] for x in visual_nearest],
                       [s["surface_distance_m"] for s in samples], atol=1e-7)
    steps = sorted({s["step"] for s in samples})
    by_finger = {}
    for finger in (9, 10):
        selected = [s for s in samples if s["finger"] == finger]
        total = sum(s["force_n"] for s in selected)
        parts = {}
        for part in sorted({int(labels[s["source_face"]]) for s in selected}):
            ss = [s for s in selected if int(labels[s["source_face"]]) == part]
            fs = [sum(s["force_n"] for s in ss if s["step"] == step) for step in steps]
            per_frame_share = [f / sum(s["force_n"] for s in selected if s["step"] == step)
                               for step, f in zip(steps, fs)]
            parts[str(part)] = dict(mean_normal_force_n=float(np.mean(fs)),
                aggregate_normal_force_fraction=sum(fs) / total,
                per_frame_fraction_range=[min(per_frame_share), max(per_frame_share)],
                present_frames=sum(f > 0 for f in fs), audited_frames=len(steps),
                visual_distance_mm=range_mm([s["surface_distance_m"] for s in ss]))
        by_finger[str(finger)] = parts
    unknown = [s for s in samples if s["surface_distance_m"] > .003]
    geometry = None
    if unknown:
        pts = np.asarray([s["source_point"] for s in unknown])
        center = np.asarray(asset["source_center_m"])
        nc = nearest(collision.triangles, pts - center)
        projected = np.asarray([x[2] for x in nc]) + center
        cv = nearest(visual.triangles, projected)
        other = visual.triangles[~np.isin(labels, row["allowed_parts"])]
        nd = nearest(other, pts)
        geometry = dict(
            unknown_points=len(unknown),
            nearest_visual_parts=sorted({int(labels[s["source_face"]]) for s in unknown}),
            contact_to_visual_distance_mm=range_mm([s["surface_distance_m"] for s in unknown]),
            contact_to_raw_collision_distance_mm=range_mm([x[1] for x in nc]),
            nearest_collision_surface_to_visual_mm=range_mm([x[1] for x in cv]),
            nearest_collision_surface_visual_parts=sorted({int(labels[x[0]]) for x in cv}),
            contact_to_non_target_part_distance_mm=range_mm([x[1] for x in nd]))
    return dict(trial=row["global_trial"], task=row["part_task"],
        physical_success=row["physical_success"], final_lift_m=row["audit"]["final_lift_m"],
        old_task_success=row["task_success"], fingers=by_finger, geometry=geometry,
        visual_sha256=sha(visual_path), collision_sha256=sha(collision_path))


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("run", type=Path)
    ap.add_argument("--output", type=Path, required=True)
    args = ap.parse_args()
    source = args.run.resolve() / "analysis/records.json"
    rows = json.loads(source.read_text())
    labels = {oid: np.load(DATA / "annotations" / f"{oid}.npz")["face_part_ids"]
              for oid in {r["object_id"] for r in rows}}
    for row in rows:
        assert evaluate(row, labels[row["object_id"]], .003) == row["task_success"], row["global_trial"]
    methods = {}
    for method in sorted({r["method"] for r in rows}):
        rs = [r for r in rows if r["method"] == method]
        settings = []
        for tolerance in (.002, .003, .004, .005, .006):
            for minimum_share in (None, .5, .8, .9):
                passed = [r["global_trial"] for r in rs
                          if evaluate(r, labels[r["object_id"]], tolerance, minimum_share)]
                settings.append(dict(mapping_tolerance_mm=tolerance * 1000,
                    rule="all_contacts" if minimum_share is None else "per_finger_per_frame_force_fraction",
                    minimum_fraction=minimum_share, successes=len(passed), successful_trials=passed))
        methods[method] = dict(trials=len(rs), physical_successes=sum(r["physical_success"] for r in rs),
            published_task_successes=sum(r["task_success"] for r in rs), sensitivity=settings)
    cid = p.connect(p.DIRECT)
    try:
        uid = p.loadURDF(str(DATA / "simulation/025_mug/model.urdf"), physicsClientId=cid)
        margin = float(p.getDynamicsInfo(uid, -1, physicsClientId=cid)[11])
    finally:
        p.disconnect(cid)
    result = dict(
        scope="Offline metric diagnosis; original results and online algorithm unchanged",
        source_records=str(source), source_records_sha256=sha(source),
        script_sha256=sha(Path(__file__)), bullet_loaded_mug_collision_margin_m=margin,
        old_metric_reproduced_for_all_trials=True,
        caveats=["Thresholds are post-hoc sensitivity settings, not calibrated new standards.",
                 "Force fractions measure normal-force distribution, not gravity support or full wrenches.",
                 "The recorded normal force cutoff was >0.01 N; unrecorded weaker contacts cannot be audited.",
                 "All successful-trial audits cover the last 30 physics frames (0.5 s), not all execution phases.",
                 "Nearest visual part is evidence, not a guarantee of collision-surface semantic identity."],
        cases=[detail(r, labels[r["object_id"]]) for r in rows if r["global_trial"] in (3, 8, 21, 23)],
        methods=methods)
    assert sha(source) == result["source_records_sha256"]
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(result, ensure_ascii=False, indent=2) + "\n")
    print(json.dumps(dict(output=str(args.output.resolve()),
                         original_metric_verified=len(rows),
                         collision_margin_mm=margin * 1000), ensure_ascii=False))


if __name__ == "__main__":
    main()
