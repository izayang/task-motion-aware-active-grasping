"""Build transparent simulation approximations of the reviewed source meshes."""
import hashlib
import argparse
import json
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
import pybullet as p
import trimesh

REPO = Path(__file__).resolve().parents[2]
DATA = REPO / 'data/contact_regions'
MASSES = {'040_large_marker':.025,'025_mug': .12, '043_phillips_screwdriver': .10, '048_hammer': .65,
          '033_spatula': .05, 'polyhaven_wooden_spoon': .08, '006_mustard_bottle': .60}


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--objects',nargs='+');args=parser.parse_args()
    for item in json.loads((DATA / 'catalog.json').read_text())['objects']:
        if args.objects and item['object_id'] not in args.objects:continue
        oid = item['object_id']; out = DATA / 'simulation' / oid
        out.mkdir(parents=True, exist_ok=True)
        source = REPO / item['source_obj']; mesh = trimesh.load(source, process=False)
        center = mesh.bounds.mean(axis=0)
        mesh = trimesh.Trimesh(vertices=mesh.vertices-center, faces=mesh.faces, process=False)
        mesh.export(out / 'visual.obj')
        collision = out / 'collision.obj'
        if not collision.exists():
            p.vhacd(str(out/'visual.obj'), str(collision), str(out/'vhacd.log'),
                    resolution=500000, concavity=.001, maxNumVerticesPerCH=32, depth=20)
        assert collision.stat().st_size > 100
        mass = MASSES[oid]; x,y,z = mesh.extents
        inertia = mass/12 * np.array([y*y+z*z,x*x+z*z,x*x+y*y])
        robot = ET.Element('robot',name=oid); link = ET.SubElement(robot,'link',name='object')
        inertial = ET.SubElement(link,'inertial');ET.SubElement(inertial,'mass',value=str(mass))
        ET.SubElement(inertial,'inertia',ixx=str(inertia[0]),iyy=str(inertia[1]),izz=str(inertia[2]),ixy='0',ixz='0',iyz='0')
        for kind, filename in [('visual','visual.obj'),('collision','collision.obj')]:
            geom=ET.SubElement(ET.SubElement(link,kind),'geometry')
            ET.SubElement(geom,'mesh',filename=str(out/filename))
        contact=ET.SubElement(link,'contact');ET.SubElement(contact,'lateral_friction',value='0.8')
        ET.ElementTree(robot).write(out/'model.urdf',encoding='unicode',xml_declaration=True)
        record=dict(object_id=oid,source_obj=str(source.relative_to(REPO)),source_sha256=hashlib.sha256(source.read_bytes()).hexdigest(),
                    source_center_m=center.tolist(),dimensions_m=mesh.extents.tolist(),scale=1.,
                    mass_kg=mass,mass_status='declared approximate simulation mass, not measured',
                    inertia='axis-aligned bounding-box approximation',friction=.8,
                    collision='VHACD convex decomposition, resolution=500000, concavity=0.001, 32 vertices/hull',
                    collision_sha256=hashlib.sha256(collision.read_bytes()).hexdigest(),
                    vhacd_hulls=sum(1 for line in collision.read_text().splitlines() if line.startswith('o ')))
        (out/'asset.json').write_text(json.dumps(record,indent=2)+'\n')
        print(oid,record['vhacd_hulls'],flush=True)


if __name__=='__main__':main()
