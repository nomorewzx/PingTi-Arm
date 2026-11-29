"""Static visual comparison with native Fusion captures, not a policy run.

Match camera extrinsics, orthographic span and actual joint angle, using the
same Fusion-derived materials as the current picking model.
"""
import json
from pathlib import Path
import xml.etree.ElementTree as ET
import cv2
import mujoco
import numpy as np
from PIL import Image,ImageDraw,ImageFont
from gripper import opening_to_cad

HERE=Path(__file__).resolve().parent
OUT=HERE/'outputs/gripper_fusion_materials/comparisons'
NATIVE=HERE/'outputs/fusion_gripper_audit'

def main():
    OUT.mkdir(parents=True,exist_ok=True)
    root=ET.parse(HERE/'robot_kinematics.xml').getroot()
    root.find('compiler').set('meshdir',str(HERE/'assets'))
    for tex in root.findall('./asset/texture'):
        if tex.get('type')=='skybox':tex.set('rgb1','.98 .98 .98');tex.set('rgb2','.98 .98 .98')
    world=root.find('worldbody')
    head=root.find('./visual/headlight');head.set('ambient','.58 .58 .58');head.set('diffuse','.45 .45 .45');head.set('specular','.04 .04 .04')
    ET.SubElement(world,'light',pos='0 .5 1.5',dir='0 0 -1',diffuse='.08 .08 .08')
    ET.SubElement(world,'camera',name='fusion_side',pos='.280 .473 1.034',xyaxes='0 1 0 0 0 1',orthographic='true',fovy='.16')
    ET.SubElement(world,'camera',name='fusion_top',pos='-.036 .473 1.35',xyaxes='1 0 0 0 1 0',orthographic='true',fovy='.16')
    m=mujoco.MjModel.from_xml_string(ET.tostring(root,encoding='unicode'));d=mujoco.MjData(m)
    for i in range(m.ngeom):
        if not m.geom(i).name.startswith(('visual_roll_','visual_jaw_','match_')):m.geom_group[i]=5
    opt=mujoco.MjvOption();opt.geomgroup[5]=0
    font=ImageFont.truetype('/System/Library/Fonts/Helvetica.ttc',22)
    sheets=[];camera_probe={}
    with mujoco.Renderer(m,height=960,width=1200) as renderer:
        for pct in [0,50,100]:
            d.qpos[m.jnt_qposadr[m.joint('gripper_moving').id]]=opening_to_cad(pct)
            mujoco.mj_forward(m,d)
            sheet=Image.new('RGB',(1600,1370),(17,28,38));draw=ImageDraw.Draw(sheet)
            draw.text((18,12),f'SAME ACTUAL CAD ANGLE | {pct}% = {-12+1.02*pct:g} deg | same camera / same orthographic span',font=font,fill='white')
            for row,view in enumerate(['side','top']):
                renderer.update_scene(d,camera='fusion_'+view,scene_option=opt)
                im=renderer.render().copy();cv2.imwrite(str(OUT/f'matched_{view}_{pct:03d}.png'),cv2.cvtColor(im,cv2.COLOR_RGB2BGR))
                native=Image.open(NATIVE/f'fusion_{view}_{pct:03d}.png').convert('RGB').resize((800,640))
                sim=Image.fromarray(im).resize((800,640))
                y=65+row*665;sheet.paste(native,(0,y));sheet.paste(sim,(800,y))
                draw.text((18,y-25),'FUSION NATIVE SCREENSHOT | '+view.upper(),font=font,fill='white')
                draw.text((818,y-25),'MUJOCO | '+view.upper()+' | Fusion source materials',font=font,fill='white')
            sheet.save(OUT/f'comparison_{pct:03d}.png');sheets.append(sheet)
        # Record the camera actually used by the earlier free-view video.
        old=mujoco.MjvCamera();old.type=mujoco.mjtCamera.mjCAMERA_FREE;old.orthographic=1
        old.lookat[:]=[-.036,.473,1.034];old.distance=.25;old.azimuth=0;old.elevation=0
        renderer.update_scene(d,camera=old,scene_option=opt)
        camera_probe={'old_video_side_camera_eye_m':renderer.scene.camera[0].pos.tolist(),'old_video_side_camera_forward':renderer.scene.camera[0].forward.tolist(),'fusion_side_camera_eye_m':[.280,.473,1.034],'fusion_side_camera_forward':[-1,0,0]}
    explanation={'camera_comparison':camera_probe,'matched_views':{'side_eye_m':[.280,.473,1.034],'top_eye_m':[-.036,.473,1.35],'lookat_m':[-.036,.473,1.034],'orthographic_height_m':.16,'width_height_px':[1200,960]},'actual_angles_deg':[-12,39,90],'material_source':'assets/fusion_gripper_materials.json; same per-body materials in the current harvesting model','remaining_visual_differences':['Fusion edge outlines and CAD grid vs MuJoCo surface shading','Different lighting/material model','Small STEP tessellation differences'],'previous_50_percent_image':{'time_s':3.,'command_opening_pct':50.,'actual_joint_opening_pct':56.0161452100439,'fusion_screenshot_actual_pct':50.}}
    (OUT/'comparison_notes.json').write_text(json.dumps(explanation,indent=2));print(json.dumps(explanation,indent=2))

if __name__=='__main__':main()
