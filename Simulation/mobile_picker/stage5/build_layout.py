"""Build the right-hand mast as an independent, directly runnable design revision."""
import copy
import xml.etree.ElementTree as ET
import numpy as np
import trimesh
from layout import HERE, ORIGINAL, PARENT, moves, read, save, upright_body

OFFSET_MM = 90
RAIL_LENGTH_MM = 240
RAIL_CENTER_MM = 20
# Moving chain outlet, strain-relief lead, rail-side run, outer face of upright, head tail.
USB_MM = np.array([(132,50,620),(132,50,628),(115,70,660),(115,-30,710),
                   (105,-86,740),(105,-86,1110),(112,-65,1150),
                   (120,-30,1184),(116,-30,1184)],dtype=float)

def move_vertices(vertices,name):
    result=vertices.copy()
    if moves(name):
        result[...,0] += OFFSET_MM / 1000
    elif name.startswith('10_') and '+2020后横梁_' in name:
        result[...,0] = result[...,0] * (RAIL_LENGTH_MM/180) + RAIL_CENTER_MM/1000
    return result

def new_visual_meshes(assets):
    # Source triangle counts recover individual native solids from the grouped visual STL.
    from build_assets import palette
    cad=read(PARENT/'assets/cad_manifest.json')
    for group in ('metal','teal','green','black'):
        name=f'lift_top_{group}_0'
        source=PARENT/'assets'/f'{name}.stl'
        triangles=trimesh.load(source,process=False).triangles.copy()
        pos=0
        for part in cad['parts']:
            if part['group']!='lift_top' or palette(part['name'])!=group:
                continue
            end=pos+part['triangles']
            triangles[pos:end]=move_vertices(triangles[pos:end],part['name'])
            pos=end
        assert pos==len(triangles)
        target=assets/source.name
        trimesh.Trimesh(triangles.reshape(-1,3),np.arange(pos*3).reshape(-1,3),process=False).export(target)

def make_cable_parts(manifest,assets):
    ids=[]
    # Swept 5 mm cable enclosed by the Minkowski sum of its line and a +/-2.5mm cube.
    corners=np.array([[x,y,z] for x in (-2.5,2.5) for y in (-2.5,2.5) for z in (-2.5,2.5)])
    for i,(start,end) in enumerate(zip(USB_MM,USB_MM[1:])):
        hull=trimesh.convex.convex_hull(np.vstack([corners+start,corners+end])/1000)
        idx=len(manifest['parts']);file=assets/f'usb_guard_{i}.stl';hull.export(file)
        manifest['parts'].append(dict(id=idx,geom=f'self_part_{idx:03d}',name=f'Top USB upper route {i+1}',group='lift_top',body='lift_platform',offset=[0,0,0],file=str(file),bounds_m=hull.bounds.tolist(),contype=16,conaffinity=sum(1<<(8+n) for n in range(6))))
        ids.append(idx)
    return ids

def build():
    import sys
    sys.path.insert(0,str(PARENT))
    assets=HERE/'assets';assets.mkdir(exist_ok=True)
    new_visual_meshes(assets)
    manifest=read(ORIGINAL/'collision_manifest.json')
    for p in manifest['parts']:
        if '+2020后横梁_' in p['name']:
            mesh=trimesh.load(p['file'],process=False)
            mesh.vertices=move_vertices(mesh.vertices,p['name'])
            file=assets/f'long_{p["geom"]}.stl';mesh.export(file)
            p['file']=str(file);p['bounds_m']=mesh.bounds.tolist()
        elif moves(p['name']):
            p['bounds_m']=move_vertices(np.array(p['bounds_m']),p['name']).tolist()
    ids=make_cable_parts(manifest,assets)
    for input_file,output_name in [(ORIGINAL/'robot_guard.xml','robot_guard.xml'),(ORIGINAL/'scene.xml','scene.xml'),(PARENT/'robot_kinematics.xml','robot_kinematics.xml')]:
        root=ET.parse(input_file);nodes=root.getroot()
        nodes.find('compiler').set('meshdir',str(PARENT/'assets'))
        asset=nodes.find('asset');platform=nodes.find('.//body[@name="lift_platform"]')
        carriage=upright_body(nodes,manifest['parts']);carriage.set('pos',f'{OFFSET_MM/1000} 0 0')
        cam=platform.find('camera[@name="top"]')
        if cam is not None:
            platform.remove(cam);carriage.append(cam)
        for mesh in asset.findall('mesh'):
            name=mesh.get('name')
            if name.startswith('lift_top_') and (assets/f'{name}.stl').exists():
                mesh.set('file',str(assets/f'{name}.stl'))
            if name.startswith('collision_mesh_'):
                mesh.set('file',manifest['parts'][int(name.split('_')[-1])]['file'])
        if output_name!='robot_guard.xml':
            for i,(a,b) in enumerate(zip(USB_MM,USB_MM[1:])):
                ET.SubElement(platform,'geom',name=f'camera_usb_{i}',type='capsule',fromto=' '.join(map(str,np.r_[a,b]/1000)),size='.0025',rgba='.11 .17 .15 1',group='2',contype='0',conaffinity='0')
        if output_name!='robot_kinematics.xml':
            for idx in ids:
                p=manifest['parts'][idx];mesh_name=f'cable_hull_{idx}'
                ET.SubElement(asset,'mesh',name=mesh_name,file=p['file'],maxhullvert='-1')
                ET.SubElement(platform,'geom',name=p['geom'],type='mesh',mesh=mesh_name,rgba='0 0 0 0',group='5',contype='16',conaffinity=str(p['conaffinity']),margin='.002')
        root.write(HERE/output_name,encoding='unicode')
    save('collision_manifest.json',manifest)
    cfg=read(ORIGINAL/'config.json');cfg['arm_stow_pose']['base_yaw']=0.
    cfg['arm_stow_release_waypoints']=[]
    cfg['arm_stow_reference']='SO-ARM folded Rest, straight ahead'
    cfg['camera_kinematics_xml']=str(HERE/'robot_kinematics.xml')
    cfg['mast_offset_mm']=OFFSET_MM
    save('config.json',cfg)

if __name__=='__main__':
    build()
