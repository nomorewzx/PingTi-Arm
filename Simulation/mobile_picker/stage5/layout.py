"""Reuse the rear crossbar and slide the upright, gussets, camera head and their fasteners."""
import json
import xml.etree.ElementTree as ET
from pathlib import Path
import sys
import numpy as np

HERE = Path(__file__).resolve().parent
PARENT = HERE.parent
ORIGINAL = PARENT / 'stage4'
sys.path.insert(0, str(ORIGINAL))
from robot_safety import RobotSafety

def read(path):
    return json.loads(path.read_text())

def save(name, data):
    (HERE/name).write_text(json.dumps(data, ensure_ascii=False, indent=2)+'\n')

def moves(name):
    if not name.startswith('10_'):
        return False
    leaf = name.partition('+')[2]
    return not leaf.startswith(('2020后横梁','后横梁L支架','后支架','横梁连接','横梁背槽'))

def upright_body(root, parts):
    platform = root.find('.//body[@name="lift_platform"]')
    carriage = ET.SubElement(platform, 'body', name='camera_carriage')
    for part in parts:
        if moves(part['name']):
            geom = platform.find(f'geom[@name="{part["geom"]}"]')
            if geom is not None:
                platform.remove(geom)
                carriage.append(geom)
            part['body'] = 'camera_carriage'
    return carriage

def prepare_guard(folder):
    manifest = read(ORIGINAL/'collision_manifest.json')
    root = ET.parse(ORIGINAL/'robot_guard.xml')
    carriage = upright_body(root,manifest['parts'])
    root.write(folder/'robot_guard.xml',encoding='unicode')
    (folder/'collision_manifest.json').write_text(json.dumps(manifest))
    return root,carriage

def compare():
    from tempfile import TemporaryDirectory
    with TemporaryDirectory() as folder:
        prepare_guard(Path(folder))
        guard=RobotSafety(Path(folder))
    cfg=read(ORIGINAL/'config.json')
    rest={**cfg['arm_stow_pose'],'base_yaw':0.}
    nav=cfg['arm_navigation_pose']
    mast=[p['id'] for p in guard.parts if '+2020相机立杆_' in p['name']]
    arm=[p['id'] for p in guard.parts if p['group'] in guard.manifest['moving_groups']]
    results=[]
    for shift in [0,35,-35,45,-45,55,-55,60,-60,65,-65,75,-75,90,-90]:
        guard.m.body('camera_carriage').pos[0]=shift/1000
        result=guard.state(rest)
        gap=min(guard._distance(i,j) for i in mast for j in arm)
        path=guard.segment(rest,nav) if result['clearance_satisfied'] else None
        results.append(dict(offset_mm=shift,rest_gap_mm=result['minimum_clearance_m']*1000,
                            mast_arm_gap_mm=gap*1000,rest_to_nav=path))
        print(shift,round(gap*1000,1),round(result['minimum_clearance_m']*1000,2),path and path['safe'],flush=True)
    save('candidates.json',results)

if __name__=='__main__':
    compare()
