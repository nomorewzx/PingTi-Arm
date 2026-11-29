"""Static CAD pose review and RGB-only navigation-view probe."""
import json,sys,xml.etree.ElementTree as ET
from pathlib import Path
import cv2,mujoco,numpy as np
HERE=Path(__file__).resolve().parent;PARENT=HERE.parent
sys.path.insert(0,str(PARENT));sys.path.insert(0,str(PARENT/'stage3'))
from natural_vision import NaturalTreePerception,Observation
cfg=json.loads((HERE/'config.json').read_text());old=json.loads((PARENT/'stage3/config.json').read_text())['arm_navigation_pose']
poses={'old':old,'stow':cfg['arm_stow_pose'],'nav_compact':cfg['arm_navigation_pose'],'nav_side':{**cfg['arm_navigation_pose'],'base_yaw':.35},'observe':cfg['arm_observation_seed']}
root=ET.parse(PARENT/'robot_kinematics.xml').getroot();root.find('compiler').set('meshdir',str(PARENT/'assets'));w=root.find('worldbody')
ET.SubElement(w,'geom',type='plane',size='2 2 .01',rgba='.73 .76 .77 1',contype='0',conaffinity='0');ET.SubElement(w,'light',pos='2 2 3',directional='true',dir='-1 -1 -1',diffuse='.8 .8 .8',ambient='.3 .3 .3')
def cam(name,eye,target):
 z=np.array(eye)-target;z/=np.linalg.norm(z);x=np.cross([0,0,1],z);x/=np.linalg.norm(x)
 ET.SubElement(w,'camera',name=name,pos=' '.join(map(str,eye)),xyaxes=' '.join(map(str,np.r_[x,np.cross(z,x)])),fovy='45')
cam('review',[1.45,1.45,1.25],np.array([0,.03,.70]));m=mujoco.MjModel.from_xml_string(ET.tostring(root,encoding='unicode'));d=mujoco.MjData(m);r=mujoco.Renderer(m,height=700,width=800)
views={}
for name,q in poses.items():
 for n,v in q.items():d.qpos[m.jnt_qposadr[m.joint(n).id]]=v
 mujoco.mj_forward(m,d);r.update_scene(d,camera='review');im=r.render().copy();cv2.putText(im,name.upper(),(24,36),cv2.FONT_HERSHEY_SIMPLEX,.8,(20,30,40),2,cv2.LINE_AA);views[name]=im;cv2.imwrite(str(HERE/f'pose_{name}.png'),cv2.cvtColor(im,cv2.COLOR_RGB2BGR))
cv2.imwrite(str(HERE/'initial_pose_comparison.png'),cv2.cvtColor(np.concatenate([views['old'],views['stow']],axis=1),cv2.COLOR_RGB2BGR));r.close()
m=mujoco.MjModel.from_xml_path(str(HERE/'scene.xml'));d=mujoco.MjData(m);r=mujoco.Renderer(m,height=480,width=640)
for name in ['nav_compact','nav_side']:
 q=poses[name]
 for n,v in q.items():d.qpos[m.jnt_qposadr[m.joint(n).id]]=v
 mujoco.mj_forward(m,d);ims={}
 for camera in ['top','wrist']:
  r.update_scene(d,camera=camera);ims[camera]=r.render().copy();cv2.imwrite(str(HERE/f'{name}_{camera}.png'),cv2.cvtColor(ims[camera],cv2.COLOR_RGB2BGR))
 p=NaturalTreePerception(cfg);seen=p.observe(Observation(0,q,ims['top'],ims['wrist']));print(name,json.dumps(seen),flush=True)
r.close()
