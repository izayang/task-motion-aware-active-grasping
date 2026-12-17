"""Export measured observations, reconstructed TSDF and logged candidates.

This is offline replay, not a fresh trial or a complete-mesh render. No
runtime model, physics or planner is modified. Render points are downsampled.
"""
import base64
import gzip
import hashlib
import json
import sys
from pathlib import Path
from types import SimpleNamespace, ModuleType

import numpy as np
import open3d as o3d

REPO = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(REPO / 'src'))
# The two math-only modules do not require a live ROS package initializer.
package = ModuleType('active_grasp')
package.__path__ = [str(REPO / 'src/active_grasp')]
sys.modules['active_grasp'] = package
from active_grasp.part_task import ObservedPartMap
from active_grasp.graspgen_geometry import contact_evidence

BASE = REPO / 'outputs/focused_efficiency_20261118/paired_64'
DEST = REPO / 'outputs/process_visualization_20261118'
CASES = [(43, 'Mug · Handle'), (48, 'Mug · Inner and outer walls'), (63, 'Screwdriver · Shaft')]


def compact(points, labels, size=.0035):
    if not len(points):
        return []
    _, ids = np.unique(np.c_[np.floor(points/size).astype(int), labels], axis=0, return_index=True)
    return np.c_[np.rint(points[ids]*1000).astype(int), labels[ids]].tolist()


def pack(name, data):
    raw = json.dumps(data, ensure_ascii=False, separators=(',', ':'), allow_nan=False).encode()
    payload = base64.b64encode(gzip.compress(raw, compresslevel=6)).decode()
    (DEST / (name + '.b64')).write_text(payload)
    print(name, len(raw), 'raw bytes;', len(payload), 'encoded bytes', flush=True)


def main():
    DEST.mkdir(parents=True, exist_ok=True)
    rows = json.loads((BASE/'analysis/evaluation_records.json').read_text())
    clouds, volumes, candidates, manifest = [], [], [], []
    for trial, name in CASES:
        row = next(r for r in rows if r['global_trial'] == trial)
        source = BASE / f'observations_{trial:02d}.npz'
        data = np.load(source)
        intr = SimpleNamespace(**dict(zip(('fx','fy','cx','cy','width','height'), data['intrinsic'])))
        traces = json.loads((BASE/f'backend_trace_{trial:02d}.json').read_text())
        semantic = json.loads((BASE/f'part_trace_{trial:02d}.json').read_text())
        lo, hi = np.array(row['audit']['bbox_min']), np.array(row['audit']['bbox_max'])
        origin = np.r_[(lo[:2]+hi[:2])/2-.15, lo[2]-.05]
        task_pose = np.eye(4); task_pose[:3,3] = origin
        tsdf = o3d.pipelines.integration.UniformTSDFVolume(length=.3, resolution=40,
            sdf_trunc=.03, color_type=o3d.pipelines.integration.TSDFVolumeColorType.NoColor)
        cam = o3d.camera.PinholeCameraIntrinsic(int(intr.width),int(intr.height),intr.fx,intr.fy,intr.cx,intr.cy)
        memory = ObservedPartMap()
        common = dict(trial=trial, name=name, allowed=row['allowed_parts'],
            center=np.rint((lo+hi)/2*1000).astype(int).tolist(),
            elapsed=[round(x['elapsed_s'],2) for x in row['observation_trace']],
            total=round(row['total_task_s'],2), success=row['primary_part_success'])
        cloud = dict(common, frames=[])
        volume = dict(common, origin=np.round(origin*1000,3).tolist(), voxel=7.5, frames=[])
        candidate = dict(common, frames=[], decisions=[])
        for i,(depth,labels,pose) in enumerate(zip(data['depths'],data['labels'],data['poses'])):
            memory.integrate(depth,labels,pose,intr)
            assert len(memory.points) == semantic[i]['accumulated_surface_points']
            assert np.isin(memory.labels,row['allowed_parts']).sum() == traces[i]['observed_allowed_points']
            current = ObservedPartMap(); current.integrate(depth,labels,pose,intr)
            accum=compact(memory.points,memory.labels)
            gray=np.clip((1-depth[::2,::2])*200,0,200).astype(np.uint8)
            image=base64.b64encode(np.dstack((gray,labels[::2,::2].astype(np.uint8))).tobytes()).decode()
            frame=dict(points=accum, current=compact(current.points,current.labels),
                camera=np.round(pose,5).tolist(), pixels=semantic[i]['visible_allowed_pixels'],
                count=len(memory.points), allowed_count=int(np.isin(memory.labels,row['allowed_parts']).sum()),
                image=image)
            cloud['frames'].append(frame)
            rgbd=o3d.geometry.RGBDImage.create_from_color_and_depth(
                o3d.geometry.Image(np.zeros_like(depth)), o3d.geometry.Image(depth), depth_scale=1.,
                convert_rgb_to_intensity=False)
            tsdf.integrate(rgbd,cam,np.linalg.inv(pose)@task_pose)
            grid=np.asarray(tsdf.extract_volume_tsdf()).reshape(40,40,40,2)
            # Check Open3D's flatten order against its own sampled map cloud.
            vox=tsdf.extract_voxel_point_cloud()
            coords=np.floor(np.asarray(vox.points)/.0075).astype(int)
            values=np.asarray(vox.colors)[:,0]*2-1
            if len(coords):
                np.testing.assert_allclose(grid[tuple(coords.T)][...,0],values,atol=1e-5)
            # Export only the four displayed categories, not 254 unused levels.
            quant=np.where(grid[...,1]>0,np.where(abs(grid[...,0])<.2,2,
                np.where(grid[...,0]>0,1,3)),0).astype(np.uint8)
            points=np.asarray(tsdf.extract_point_cloud().points)+origin
            keep=(points>lo-.018).all(1)&(points<hi+.018).all(1)
            surface=compact(points[keep],np.ones(keep.sum(),int),.004)
            mesh=tsdf.extract_triangle_mesh()
            vertices=np.asarray(mesh.vertices)+origin; triangles=np.asarray(mesh.triangles)
            in_box=(vertices>lo-.018).all(1)&(vertices<hi+.018).all(1)
            mesh.vertices=o3d.utility.Vector3dVector(vertices)
            mesh.triangles=o3d.utility.Vector3iVector(triangles[in_box[triangles].all(1)])
            mesh.remove_unreferenced_vertices()
            if len(mesh.triangles)>500:mesh=mesh.simplify_quadric_decimation(500)
            model=dict(vertices=np.rint(np.asarray(mesh.vertices)*1000).astype(int).tolist(),
                       triangles=np.asarray(mesh.triangles).tolist())
            centers=np.asarray(mesh.vertices)[np.asarray(mesh.triangles)].mean(1)
            model['target_nearby']=(memory.nearest(centers)[0]<.012).astype(int).tolist()
            volume['frames'].append(dict(grid=base64.b64encode(quant.tobytes()).decode(),
                surface=surface, mesh=model, observed=int((grid[...,1]>0).sum())))
            tracks=sorted([r for r in traces[i].get('tracks',[]) if r['compatible']],key=lambda r:-r['priority'])[:3]
            display=[]
            for track in tracks:
                mat=np.array(track['pose']); evidence=contact_evidence(memory.points,memory.labels,[mat],row['allowed_parts'])[0]
                width=evidence['width']; half=width/2+.004
                local=np.array([[-half,0,.112],[-half,0,.065],[half,0,.065],[half,0,.112]])
                wire=local@mat[:3,:3].T+mat[:3,3]
                display.append(dict(id=track['id'],score=round(track['score'],3),priority=round(track['priority'],3),
                    history=len(track['history']),stable=track['stable'],
                    wire=np.rint(wire*1000).astype(int).tolist(),
                    contacts=np.rint(evidence['points']*1000).astype(int).tolist()))
            candidate['frames'].append(dict(points=accum, tracks=display,
                total=traces[i].get('hypotheses',0),compatible=traces[i].get('compatible',0),
                stable=traces[i].get('stable_pose_tracks',0), stage=row['observation_trace'][i]['phase']))
        for dec in row['path_decisions']:
            scores=np.asarray(dec['scores'],float)
            candidate['decisions'].append(dict(frame=dec['frame'],chosen=dec['chosen'],
                fallback=dec['field'].get('fallback',''),
                views=[dict(id=j,score=round(float(scores[j]),4) if np.isfinite(scores[j]) else None,
                    geometry=round(float(dec['geometry_gains'][j]),3), information=round(float(dec['task_gains'][j]),4),
                    time=round(float(path['duration_s']),2) if path.get('duration_s') is not None else None,
                    feasible=path['feasible'])
                    for j,path in enumerate(dec['paths'])]))
        clouds.append(cloud); volumes.append(volume); candidates.append(candidate)
        manifest.append(dict(trial=trial, observations=str(source.relative_to(REPO)),
            observation_sha256=hashlib.sha256(source.read_bytes()).hexdigest(),
            frames=len(data['depths']), part_map_count_verified=True,
            tsdf='Reintegrated saved raw depths using the unchanged 0.3 m/40 voxel/30 mm truncation Open3D local mapping settings and recorded camera transforms; not a saved runtime tensor.',
            display='Visible part point clouds downsampled to 3.5 mm and rounded to 1 mm. TSDF values quantized for display; no hidden geometry inputs.'))
        print('Processed',trial,flush=True)
    pack('cloud',clouds);pack('tsdf',volumes);pack('candidates',candidates)
    (DEST/'provenance.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2)+'\n')


if __name__=='__main__':main()
