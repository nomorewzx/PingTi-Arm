"""Robot-relative close-up replay of recorded poses, for evaluation only."""
import argparse,json,sys,xml.etree.ElementTree as ET
from pathlib import Path
import cv2,mujoco,numpy as np
from scipy.spatial.transform import Rotation
HERE=Path(__file__).resolve().parent;PARENT=HERE.parent;sys.path.insert(0,str(PARENT))
from run import Video,label

def main(name):
    out=HERE/'outputs'/name;trace=json.loads((out/'joint_trace.json').read_text());private=json.loads((out/'evaluation_only.json').read_text());vision=json.loads((out/'perception_trace.json').read_text());safety=json.loads((out/'safety_trace.json').read_text());vt=np.array([x['time'] for x in vision]);st=np.array([x['time'] for x in safety['samples']])
    root=ET.parse(PARENT/'robot_kinematics.xml').getroot();root.find('compiler').set('meshdir',str(PARENT/'assets'));world=root.find('worldbody');base=world.find('body[@name="mobile_base"]')
    for j in list(base.findall('joint')):base.remove(j)
    ET.SubElement(base,'freejoint',name='replay_base');act=root.find('actuator')
    for a in list(act):
        if a.get('name') in ['base_x','base_y','base_heading']:act.remove(a)
    ET.SubElement(world,'geom',type='plane',size='2 2 .01',rgba='.74 .77 .78 1',contype='0',conaffinity='0');ET.SubElement(world,'light',pos='2 2 3',directional='true',dir='-1 -1 -1',diffuse='.8 .8 .8',ambient='.3 .3 .3')
    eye=np.array([.95,1.1,1.10]);target=np.array([0,.07,.88]);z=eye-target;z/=np.linalg.norm(z);x=np.cross([0,0,1],z);x/=np.linalg.norm(x)
    ET.SubElement(world,'camera',name='replay_close',pos=' '.join(map(str,eye)),xyaxes=' '.join(map(str,np.r_[x,np.cross(z,x)])),fovy='42')
    m=mujoco.MjModel.from_xml_string(ET.tostring(root,encoding='unicode'));d=mujoco.MjData(m);r=mujoco.Renderer(m,height=600,width=800);video=Video(out/'pose_transitions_closeup.mp4',800,600,20);count=0
    try:
        for sample,evaluation in zip(trace,private):
            t=sample['time']
            if t<1.:continue
            i=min(len(vision)-1,max(0,int(np.searchsorted(vt,t,side='right')-1)));phase=vision[i]['phase']
            if not any(k in phase for k in ['STOW','REST_RELEASE','RETURN_TO_REST','OBSERVATION','FRAME_CANOPY']):continue
            for n,v in sample['joints'].items():d.qpos[m.jnt_qposadr[m.joint(n).id]]=v
            q=Rotation.from_euler('xyz',evaluation['roll_pitch_yaw']).as_quat();a=m.jnt_qposadr[m.joint('replay_base').id];d.qpos[a:a+3]=0.;d.qpos[a+3:a+7]=q[[3,0,1,2]]
            j=min(len(st)-1,max(0,int(np.searchsorted(st,t))));state=safety['samples'][j]
            for n,v in zip(safety['joint_names'],state['q']):
                if n.startswith('wheel_'):d.qpos[m.jnt_qposadr[m.joint(n).id]]=v
            mujoco.mj_forward(m,d);r.update_scene(d,camera='replay_close');image=r.render().copy();image=label(image,'RECORDED JOINT REPLAY / ROBOT-RELATIVE EXCERPT',t,phase,count)
            cv2.putText(image,f'Checked self-clearance: {state["minimum_clearance_m"]*1000:.2f} mm',(18,580),cv2.FONT_HERSHEY_SIMPLEX,.60,(20,35,45),1,cv2.LINE_AA);video.write(image);count+=1
    finally:r.close();video.close()
    (out/'pose_replay_metadata.json').write_text(json.dumps({'source':'Recorded actual joint states and body attitude from this episode','view':'Virtual robot-relative evaluation close-up, never a policy sensor','edited':True,'selection':'Stow/observation/framing phases; navigation travel omitted','fps':20,'frames':count,'duration_s':count/20},indent=2));print('Close-up replay frames',count)

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('name',nargs='?',default='checked_orchard_v3');main(p.parse_args().name)
