"""Render previous upright stow and SO-ARM-style folded stow with fixed mast."""
import json,sys,xml.etree.ElementTree as ET
from pathlib import Path
import cv2,mujoco,numpy as np
S=Path(__file__).resolve().parent.parent;P=S.parent
plan=json.loads((S/'soarm_rest/plan.json').read_text());qold=json.loads((S/'outputs/checked_orchard_v3/source/config.json').read_text())['arm_stow_pose']
root=ET.parse(P/'robot_kinematics.xml').getroot();root.find('compiler').set('meshdir',str(P/'assets'));w=root.find('worldbody')
ET.SubElement(w,'geom',type='plane',size='2 2 .01',rgba='.73 .76 .77 1',contype='0',conaffinity='0');ET.SubElement(w,'light',pos='2 2 3',directional='true',dir='-1 -1 -1',diffuse='.8 .8 .8',ambient='.3 .3 .3')
def cam(name,eye,target,fovy):
 z=np.array(eye)-target;z/=np.linalg.norm(z);x=np.cross([0,0,1],z);x/=np.linalg.norm(x);ET.SubElement(w,'camera',name=name,pos=' '.join(map(str,eye)),xyaxes=' '.join(map(str,np.r_[x,np.cross(z,x)])),fovy=str(fovy))
cam('full',[1.45,1.45,1.25],np.array([0,.03,.70]),45)
cam('close',[.0,1.35,1.03],np.array([0,.0,.88]),38)
m=mujoco.MjModel.from_xml_string(ET.tostring(root,encoding='unicode'));d=mujoco.MjData(m);r=mujoco.Renderer(m,height=700,width=800)
views={}
for name,q,title in [('previous',qold,'PREVIOUS / UPRIGHT STOW'),('soarm_rest',plan['rest'],'SO-ARM STYLE / FOLDED REST')]:
 for n,v in q.items():d.qpos[m.jnt_qposadr[m.joint(n).id]]=v
 mujoco.mj_forward(m,d)
 for camera in ['full','close']:
  r.update_scene(d,camera=camera);im=r.render().copy();cv2.putText(im,title,(20,34),cv2.FONT_HERSHEY_SIMPLEX,.68,(20,30,40),2,cv2.LINE_AA);views[name,camera]=im;cv2.imwrite(str(S/'soarm_rest'/f'{name}_{camera}.png'),cv2.cvtColor(im,cv2.COLOR_RGB2BGR))
for camera in ['full','close']:cv2.imwrite(str(S/'soarm_rest'/f'comparison_{camera}.png'),cv2.cvtColor(np.concatenate([views['previous',camera],views['soarm_rest',camera]],axis=1),cv2.COLOR_RGB2BGR))
r.close();print('Rendered unchanged mast, previous and folded rest')
