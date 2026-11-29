"""Per-native-CAD-part convex collision envelopes, independent of orchard truth."""
import json,sys,copy
from pathlib import Path
import xml.etree.ElementTree as ET
from collections import defaultdict
import mujoco,numpy as np,trimesh
HERE=Path(__file__).resolve().parent;PARENT=HERE.parent
sys.path.insert(0,str(PARENT))
from build_assets import palette
MOVING=['yaw','shoulder','elbow','wrist','roll','jaw']
BODY={'fixed':'mobile_base','lift_mid':'lift_middle','lift_top':'lift_platform','arm_base':'arm_base',**{n:n for n in MOVING},**{n:n for n in ['wheel_l_b','wheel_l_f','wheel_r_b','wheel_r_f']}}
BITS={n:1<<(8+i) for i,n in enumerate(MOVING)}

def main():
    assets=HERE/'collision_assets';assets.mkdir(parents=True,exist_ok=True)
    source=json.loads((PARENT/'assets/cad_manifest.json').read_text());grouped=defaultdict(list)
    for part in source['parts']:grouped[part['group'],palette(part['name'])].append(part)
    model=mujoco.MjModel.from_xml_path(str(PARENT/'robot_kinematics.xml'));data=mujoco.MjData(model);mujoco.mj_forward(model,data)
    parts=[]
    for (group,color),records in grouped.items():
        chunks=[x for x in source['meshes'] if x['group']==group and x['color']==color]
        tri=np.concatenate([trimesh.load(PARENT/'assets'/x['file'],process=False).triangles for x in chunks]);assert len(tri)==sum(p['triangles'] for p in records)
        start=0
        for part in records:
            native=tri[start:start+part['triangles']];start+=part['triangles']
            hull=trimesh.Trimesh(native.reshape(-1,3),np.arange(len(native)*3).reshape(-1,3),process=True).convex_hull
            i=len(parts);file=assets/f'part_{i:03d}.stl';hull.export(file)
            if group in MOVING:
                bit=BITS[group];idx=MOVING.index(group)
                affinity=16|(0 if group=='yaw' else 32)|sum(BITS[g] for j,g in enumerate(MOVING) if abs(j-idx)>1)
            else:
                # Only the fixed arm base and its bolted locating seat exclude
                # the intentional yaw-bearing interface. The mast never does.
                interface=group=='arm_base' or part['name'].startswith('07_')
                bit=32 if interface else 16
                affinity=sum(BITS.values())-(BITS['yaw'] if interface else 0)
            body=BODY[group];pivot=data.xpos[model.body(body).id].copy()
            parts.append({'id':i,'geom':f'self_part_{i:03d}','name':part['name'],'group':group,'body':body,'file':str(file.resolve()),'offset':(-pivot).tolist(),'contype':bit,'conaffinity':affinity,'original_triangles':part['triangles'],'hull_vertices':len(hull.vertices),'hull_faces':len(hull.faces),'bounds_m':hull.bounds.tolist()})
    config={'scope':'One enclosing convex hull per original substantial CAD solid; source mesh triangles preserved in original assets. Holes/concavities are conservatively filled. Same rigid body and adjacent actuated-link interfaces are excluded; yaw-to-mast is INCLUDED.','parts':parts,'safety_clearance_m':.008,'physics_contact_margin_m':.002,'continuous_sweep_bound_radius_m':2.5,'moving_groups':MOVING,'source_step':source['source'],'exclusions':['Same rigid body / fixed bolted assemblies','Adjacent actuated links at their designed joint connection','Yaw bearing to fixed arm base and locating seat only; NOT yaw to camera mast'],'tiny_detail_scope':'Same 369 substantial native solids as source assembly export; source details smaller than 8 mm may be omitted. Clearance margin supplements but does not certify their coverage.'}
    (HERE/'collision_manifest.json').write_text(json.dumps(config,ensure_ascii=False,indent=2))
    for input_xml,output_xml,strip in [(PARENT/'robot_kinematics.xml',HERE/'robot_guard.xml',True),(PARENT/'stage3/scene.xml',HERE/'scene.xml',False)]:
        root=ET.parse(input_xml).getroot();root.set('model','self_collision_checked_mobile_picker')
        root.find('compiler').set('meshdir',str((PARENT/'assets').resolve()))
        option=root.find('option');flag=option.find('flag')
        if flag is None:flag=ET.SubElement(option,'flag')
        flag.set('filterparent','disable')
        if strip:
            for parent in root.iter():
                for geom in list(parent.findall('geom')):parent.remove(geom)
            for asset in list(root.find('asset')):
                if asset.tag in ['mesh','texture','material']:root.find('asset').remove(asset)
        for p in parts:
            ET.SubElement(root.find('asset'),'mesh',name=f'collision_mesh_{p["id"]:03d}',file=p['file'],maxhullvert='-1')
            body=root.find(f'.//body[@name="{p["body"]}"]')
            ET.SubElement(body,'geom',name=p['geom'],type='mesh',mesh=f'collision_mesh_{p["id"]:03d}',pos=' '.join(map(str,p['offset'])),rgba='1 .2 .1 0',group='5',contype=str(p['contype']),conaffinity=str(p['conaffinity']),margin='.002',solref='.01 1')
        ET.indent(root);ET.ElementTree(root).write(output_xml,encoding='unicode')
    old=json.loads((PARENT/'stage3/config.json').read_text())
    if (HERE/'config.json').exists():old.update(json.loads((HERE/'config.json').read_text()))
    else:
        nav={**old['arm_navigation_pose'],'base_yaw':0.,'shoulder_pitch':0.,'elbow_pitch':1.25,'wrist_pitch':-1.65,'gripper_moving':0.}
        stow={**nav,'base_yaw':float(np.pi/2),'shoulder_pitch':-1.4,'elbow_pitch':1.4,'wrist_pitch':float(np.pi/2)}
        old.update(arm_stow_pose=stow,arm_stow_release_waypoints=[{**nav,'base_yaw':stow['base_yaw']}],arm_navigation_pose=nav,arm_observation_seed={**nav,'elbow_pitch':.8,'wrist_pitch':-1.8},target_standoff_m=1.15,safety_clearance_m=.008,pose_transition_max_velocity_rad_s=.25,pose_transition_max_acceleration_rad_s2=.50)
    (HERE/'config.json').write_text(json.dumps(old,indent=2))
    print(json.dumps({'collision_parts':len(parts),'moving_parts':sum(p['group'] in MOVING for p in parts),'camera_mast_moved':False},indent=2))

if __name__=='__main__':main()
