"""Recover per-part Fusion STEP colors without retessellating or moving CAD.

The original asset exporter grouped by a guessed palette, mixing the motor,
optics and camera fasteners. Restore body-level material assignments using
the STEP's own STYLED_ITEM -> COLOUR_RGB graph and original triangle order.
"""
import hashlib
import json
import re
from collections import defaultdict
from pathlib import Path
import numpy as np
import trimesh
from build_assets import palette,SOURCE

HERE=Path(__file__).resolve().parent

def decode_step(text):
    text=re.sub(r'\\X2\\(.*?)\\X0\\',lambda m:bytes.fromhex(m[1]).decode('utf-16-be'),text)
    text=re.sub(r'\\X\\([0-9A-Fa-f]{2})',lambda m:chr(int(m[1],16)),text)
    return text.replace("''", "'")

def body_colors(path=SOURCE):
    text=path.read_text()
    kinds='MANIFOLD_SOLID_BREP|STYLED_ITEM|PRESENTATION_STYLE_ASSIGNMENT|SURFACE_STYLE_USAGE|SURFACE_SIDE_STYLE|SURFACE_STYLE_FILL_AREA|FILL_AREA_STYLE|FILL_AREA_STYLE_COLOUR|COLOUR_RGB'
    small={};bodies={};styled={}
    for hit in re.finditer(r'#(\d+)=('+kinds+r')\((.*?);',text,re.S):
        id,kind,raw=int(hit[1]),hit[2],hit[3].replace('\n','')
        refs=[int(x) for x in re.findall(r'#(\d+)',raw)]
        if kind=='MANIFOLD_SOLID_BREP':bodies[id]=decode_step(re.search(r"'((?:''|[^'])*)'",raw)[1])
        elif kind=='STYLED_ITEM':styled[refs[-1]]=refs[:-1]
        else:small[id]=(kind,raw,refs)
    def color(id):
        kind,raw,refs=small[id]
        if kind=='COLOUR_RGB':
            name=re.search(r"'((?:''|[^'])*)'",raw)
            return {'name':decode_step(name[1]),'rgba':[float(x) for x in raw[name.end()+1:-1].split(',')]+[1.]}
        for ref in refs:
            c=color(ref)
            if c:return c
    result={}
    for id,name in bodies.items():
        values=[color(ref) for ref in styled.get(id,[])]
        if values:
            assert all(v==values[0] for v in values),(name,values)
            result[name]=values[0]
    return result

def prepare_gripper_assets():
    manifest=json.loads((HERE/'assets/cad_manifest.json').read_text())
    colors=body_colors();groups=defaultdict(list)
    calibration_file=HERE/'assets/fusion_appearance_calibration.json'
    calibration=json.loads(calibration_file.read_text()) if calibration_file.exists() else None
    for p in manifest['parts']:
        if p['group'] in ['roll','jaw']:groups[(p['group'],palette(p['name']))].append(p)
    emitted=[];materials={};id=0
    aliases={'gripper_mount:1':'visual_roll_arm_0','moving_gripper:1':'visual_jaw_arm_0','STS3215_gripper:1':'visual_roll_black_0'}
    for (group,col),parts in groups.items():
        old=[x for x in manifest['meshes'] if x['group']==group and x['color']==col]
        triangles=np.concatenate([trimesh.load(HERE/'assets'/x['file'],process=False).triangles for x in old])
        assert len(triangles)==sum(p['triangles'] for p in parts)
        start=0
        for part in parts:
            material=colors[part['name']]
            key='fusion_'+re.sub(r'[^a-z0-9]+','_',material['name'].lower()).strip('_')
            rgba=calibration['materials'][key]['render_rgba'] if calibration else material['rgba']
            materials[key]={'source_name':material['name'],'source_rgba':material['rgba'],'rgba':rgba,'specular':.18 if material['name']=='Steel - Satin' else .08,'shininess':.20 if material['name']=='Steel - Satin' else .08}
            tris=triangles[start:start+part['triangles']];start+=part['triangles']
            mesh=trimesh.Trimesh(tris.reshape(-1,3),np.arange(len(tris)*3).reshape(-1,3),process=False)
            file=f'fusion_{group}_{id:02d}.stl';mesh.export(HERE/'assets'/file)
            leaf=part['name'].split('+')[-1].split('/')[0]
            geom=aliases.get(leaf,f'visual_{group}_fusion_{id:02d}')
            emitted.append({'source_part':part['name'],'group':group,'file':file,'geom':geom,'material':key,'source_appearance':material,'triangles':len(tris),'bounds_m':mesh.bounds.tolist()})
            id+=1
    result={'source_step':str(SOURCE),'source_sha256':hashlib.sha256(SOURCE.read_bytes()).hexdigest(),'mapping':'Actual Fusion STEP body style/color; original unmodified triangles split in source concatenation order','shading':'MuJoCo specular/shininess approximate satin and painted surfaces; Fusion edge outlines and environment lighting are not transferred','reference_appearance_fit':'assets/fusion_appearance_calibration.json' if calibration else None,'materials':materials,'meshes':emitted}
    (HERE/'assets/fusion_gripper_materials.json').write_text(json.dumps(result,ensure_ascii=False,indent=2))
    return result

if __name__=='__main__':
    d=prepare_gripper_assets()
    print(json.dumps({'parts':len(d['meshes']),'materials':d['materials']},ensure_ascii=False,indent=2))
