"""GCNGrasp-VP published checkpoint and planner loss on the common camera lattice."""
import contextlib
import hashlib
import importlib.util
import json
import os
import random
import sys
from pathlib import Path

import numpy as np
import open3d as o3d
from scipy.spatial import cKDTree
import torch
import yaml

ROOT = Path(__file__).resolve().parents[2]
AUTHOR = ROOT / 'baseline/GCNGrasp-VP'
sys.path.insert(0, str(AUTHOR))


def load():
    from gcngrasp.model.gcngrasp_v2 import GCNGraspV2
    spec = importlib.util.spec_from_file_location('author_field', AUTHOR / 'gcngrasp/system/data_type/field.py')
    module = importlib.util.module_from_spec(spec)
    sys.modules[spec.name] = module
    spec.loader.exec_module(module)
    cache = ROOT / '.local/baseline/models/gcngrasp-v2'
    checkpoint = cache / 'checkpoints/best.ckpt'
    if hashlib.sha256(checkpoint.read_bytes()).hexdigest() != '9bbb1773e1419346278c3b08e4d52f0d4b65299d1ef6f72917bba915774e4503':
        raise ValueError('Unexpected checkpoint')
    os.chdir(AUTHOR)
    model = GCNGraspV2(yaml.safe_load((cache / 'model_v2aff.yaml').read_text()))
    state = torch.load(checkpoint, weights_only=True, map_location='cpu')['state_dict']
    model.load_state_dict({k.removeprefix('model.'): v for k, v in state.items()})
    return model.eval(), module.BaseIGField


def inference(model, field_type, request):
    xyz = np.asarray(request['target'])
    if len(xyz) < 3:
        return dict(reason='insufficient_visible_target', visible=len(xyz))
    seed = request['seed']
    random.seed(seed)
    np.random.seed(seed)
    torch.manual_seed(seed)
    n = max(1024, min(len(xyz) // 2, 4096))
    if n > len(xyz):
        points = xyz[np.r_[np.arange(len(xyz)), np.random.choice(len(xyz), n - len(xyz))]]
    else:
        cloud = o3d.geometry.PointCloud(o3d.utility.Vector3dVector(xyz))
        points = np.asarray(cloud.farthest_point_down_sample(n).points)
    with torch.inference_mode():
        aff = model(torch.tensor(points, dtype=torch.float32)[None], None,
                    ['screwdriver.n.01'], ['screw'])['affordance']
    field = field_type(aff['xyz'][0].numpy(), aff['score'][0].numpy()).interp(points)
    clusters = field.clusters(.9)
    if not clusters:
        return dict(reason='empty_hotspot_cluster', visible=len(xyz))
    part = clusters[0]
    scene = np.asarray(request['scene']).reshape(-1, 3)
    scene = scene[(scene[:, 2] > xyz[:, 2].min()) & (cKDTree(xyz).query(scene)[0] > .02)]
    outside = cKDTree(part.pcd).query(field.pcd)[0] > .02
    obstacles = np.concatenate([field.pcd[outside], scene])
    weights = part.ig / part.ig.sum()
    losses = []
    for eye in np.asarray(request['cameras']):
        ray = part.center - eye
        length = np.linalg.norm(ray)
        unit = ray / length
        delta = obstacles - eye
        axial = delta @ unit
        radial = np.linalg.norm(delta - axial[:, None] * unit, axis=1)
        near = obstacles[(axial >= 0) & (axial <= length + 2 * part.radius) & (radial <= 2 * part.radius)]
        occ = 0.
        if len(near):
            rays = part.pcd - eye
            rays /= np.linalg.norm(rays, axis=1, keepdims=True).clip(1e-12)
            nearest = np.full(len(part), np.inf)
            for block in np.array_split(near, max(1, int(np.ceil(len(near) / 128)))):
                offsets = part.pcd[None] - block[:, None]
                dist = np.linalg.norm(np.cross(offsets, rays), axis=-1)
                nearest = np.minimum(nearest, dist.min(axis=0))
            occ = weights @ (1 / (1 + nearest * 1000))
        orient = 1 + weights @ (part.normal @ unit)
        elev = abs(ray[2]) / max(np.linalg.norm(ray[:2]), 1e-9)
        losses.append(float(orient + .6 * occ + .2 * elev))
    return dict(losses=losses, visible=len(xyz), hotspot_points=len(part), clusters=len(clusters),
                synset='screwdriver.n.01', verb='screw')


if __name__ == '__main__':
    torch.set_num_threads(2)
    with contextlib.redirect_stdout(sys.stderr):
        model, field_type = load()
    print('ready', flush=True)
    for line in sys.stdin:
        with contextlib.redirect_stdout(sys.stderr):
            result = inference(model, field_type, json.loads(line))
        print(json.dumps(result, allow_nan=False), flush=True)
