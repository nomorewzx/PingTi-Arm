"""Fit classic-renderer color response to the supplied native Fusion captures.

This is a visual appearance approximation, not measured hardware reflectance.
Only static robot meshes and native inspection screenshots are used.
"""
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET
import cv2
import mujoco
import numpy as np
from gripper import opening_to_cad

HERE=Path(__file__).resolve().parent
CAPTURES=HERE/'outputs/fusion_gripper_audit'

def main():
    root=ET.parse(HERE/'robot_kinematics.xml').getroot()
    root.find('compiler').set('meshdir',str(HERE/'assets'))
    head=root.find('./visual/headlight')
    head.set('ambient','.58 .58 .58');head.set('diffuse','.45 .45 .45');head.set('specular','.04 .04 .04')
    world=root.find('worldbody')
    ET.SubElement(world,'light',pos='0 .5 1.5',dir='0 0 -1',diffuse='.08 .08 .08')
    ET.SubElement(world,'camera',name='fusion_side',pos='.280 .473 1.034',xyaxes='0 1 0 0 0 1',orthographic='true',fovy='.16')
    ET.SubElement(world,'camera',name='fusion_top',pos='-.036 .473 1.35',xyaxes='1 0 0 0 1 0',orthographic='true',fovy='.16')
    model=mujoco.MjModel.from_xml_string(ET.tostring(root,encoding='unicode'));data=mujoco.MjData(model)
    manifest=json.loads((HERE/'assets/fusion_gripper_materials.json').read_text())
    mapping={model.geom(x['geom']).id:x['material'] for x in manifest['meshes']}
    for i in range(model.ngeom):
        if i not in mapping:model.geom_group[i]=5
    opt=mujoco.MjvOption();opt.geomgroup[5]=0
    data.qpos[model.jnt_qposadr[model.joint('gripper_moving').id]]=opening_to_cad(50)
    mujoco.mj_forward(model,data)
    measurements={n:[] for n in manifest['materials']}
    with mujoco.Renderer(model,height=960,width=1200) as renderer:
        for view in ['side','top']:
            renderer.update_scene(data,camera='fusion_'+view,scene_option=opt)
            rgb=renderer.render().copy()
            renderer.enable_segmentation_rendering()
            renderer.update_scene(data,camera='fusion_'+view,scene_option=opt)
            seg=renderer.render().copy();renderer.disable_segmentation_rendering()
            native=cv2.cvtColor(cv2.imread(str(CAPTURES/f'fusion_{view}_050.png')),cv2.COLOR_BGR2RGB)
            for id,mat in mapping.items():
                mask=cv2.erode((seg[:,:,0]==id).astype(np.uint8),np.ones((7,7),np.uint8))>0
                if mask.sum()<50:continue
                measurements[mat].append({'view':view,'geom':model.geom(id).name,'pixels':int(mask.sum()),'native_median_rgb':np.median(native[mask],axis=0).tolist(),'render_median_rgb':np.median(rgb[mask],axis=0).tolist()})
    result={'method':'Native Fusion 50% side/top captures, registered eroded robot masks; per-material median RGB response fit for classic MuJoCo rendering','scope':'Approximate display appearance only, not measured reflectance or a physical material identification','inspection_headlight':{'ambient':[.58]*3,'diffuse':[.45]*3,'specular':[.04]*3},'inspection_key_diffuse':[.08]*3,'materials':{},'reference_files':{view:hashlib.sha256((CAPTURES/f'fusion_{view}_050.png').read_bytes()).hexdigest() for view in ['side','top']}}
    for mat,items in measurements.items():
        initial=manifest['materials'][mat]['rgba'][:3]
        # Median across visible large patches limits edge/specular sensitivity.
        ratios=[np.maximum(x['native_median_rgb'],.5)/np.maximum(x['render_median_rgb'],1.) for x in items]
        ratio=np.median(ratios,axis=0)
        rgba=np.clip(np.array(initial)*ratio,0,1).tolist()+[1.]
        result['materials'][mat]={'source_rgba':manifest['materials'][mat].get('source_rgba',manifest['materials'][mat]['rgba']),'render_rgba':rgba,'measurements':items}
    dest=HERE/'assets/fusion_appearance_calibration.json';dest.write_text(json.dumps(result,indent=2))
    print(json.dumps({n:v['render_rgba'] for n,v in result['materials'].items()},indent=2))

if __name__=='__main__':main()
