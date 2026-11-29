"""Separate stage-2 orchard: contact-driven 4WD, heightfield, dense trees.

No stage-1 files are changed. Tree labels are a declared visual-navigation aid.
"""
import json
from pathlib import Path
import xml.etree.ElementTree as ET
import cv2
import numpy as np

HERE=Path(__file__).resolve().parent
PARENT=HERE.parent

def add(parent,tag,**kwargs):return ET.SubElement(parent,tag,{k:str(v) for k,v in kwargs.items()})
def fmt(v):return ' '.join(f'{x:.9g}' for x in v)

def camera(parent,name,eye,target,fovy):
    z=np.array(eye,dtype=float)-target;z/=np.linalg.norm(z)
    x=np.cross([0,0,1],z);x/=np.linalg.norm(x);y=np.cross(z,x)
    return add(parent,'camera',name=name,pos=fmt(eye),xyaxes=fmt(np.r_[x,y]),fovy=fovy)

def main(seed=7,roughness=1.):
    assets=HERE/'assets';assets.mkdir(exist_ok=True,parents=True)
    root=ET.parse(PARENT/'robot_kinematics.xml').getroot()
    root.set('model','mobile_picker_stage2_rgb_navigation')
    root.find('compiler').set('meshdir',str(PARENT/'assets'))
    root.find('compiler').set('texturedir',str(assets))
    root.find('option').set('timestep','.005')
    root.find('option').set('iterations','80')
    world=root.find('worldbody');base=world.find('body[@name="mobile_base"]')
    for joint in list(base.findall('joint')):base.remove(joint)
    add(base,'freejoint',name='base_free');base.set('pos','0 0 .045')
    actuators=root.find('actuator')
    for a in list(actuators):
        if a.get('name') in ['base_x','base_y','base_heading']:actuators.remove(a)
    # Wheel centers/radius follow the actual STEP tire extents (150 mm diameter).
    for wheel in [b for b in base.findall('body') if b.get('name','').startswith('wheel_')]:
        wheel.find('joint').set('damping','.02')
        add(wheel,'geom',name=wheel.get('name')+'_contact',type='cylinder',size='.075 .024',quat='.707106781 0 .707106781 0',rgba='.08 .08 .08 0',contype='1',conaffinity='4',condim='6',friction='.65 .005 .0001',solref='.015 1')
        actuator=next(a for a in actuators if a.get('name')==wheel.get('name'))
        actuator.tag='motor';actuator.attrib.pop('kv',None)
        actuator.set('ctrlrange','-5 5');actuator.set('forcerange','-5 5')
    asset=root.find('asset')
    add(world,'light',pos='-2 -2 5',dir='.2 .3 -1',directional='true',diffuse='.65 .65 .60',ambient='.18 .18 .18')
    # 50 mm cells: roughness features remain appreciably wider than a tire.
    xs=np.linspace(-3,3,121);ys=np.linspace(-1,5,121);x,y=np.meshgrid(xs,ys)
    fade=np.clip((y-.25)/.35,0,1)
    h=roughness*fade*(.004*np.sin(7*y+2*x)+.003*np.sin(9*x-3*y)+.014*np.exp(-((x-.05)/.27)**2-((y-.8)/.25)**2)+.009*np.sin(2*x)*np.exp(-((y-2.0)/.55)**2))
    zmin=float(h.min());span=max(.0001,float(np.ptp(h)))
    elevation=np.clip((h-zmin)/span,0,1)
    cv2.imwrite(str(assets/'terrain.png'),np.rint(elevation*65535).astype(np.uint16))
    add(asset,'hfield',name='orchard_terrain',file=str(assets/'terrain.png'),size=f'3 3 {span} .1')
    add(world,'geom',name='terrain',type='hfield',hfield='orchard_terrain',pos=f'0 2 {zmin}',material='soil_mat',contype='4',conaffinity='1',condim='6',friction='.65 .005 .0001')
    rng=np.random.default_rng(seed)
    trees=[(1,.6,1.6),(2,-.6,3.0),(3,1.9,3.0),(4,-1.9,1.6)]
    fruit_records=[];leaf_count=0
    dictionary=cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50)
    for id,tx,ty in trees:
        add(world,'geom',name=f'tree_{id}_trunk',type='cylinder',pos=fmt([tx,ty,.75]),size='.042 .75',rgba='.30 .17 .075 1',contype='4',conaffinity='1')
        for branch in [-1,1]:
            add(world,'geom',name=f'tree_{id}_branch_{branch}',type='capsule',fromto=fmt([tx,ty,.84,tx+branch*.30,ty-.12,1.18]),size='.012',rgba='.32 .19 .08 1',contype='4',conaffinity='1')
        # 21 fruit/tree, with close bunches and mixed ripeness.
        for cluster in range(3):
            center=np.array([tx+(cluster-1)*.21,ty-.15,1.03+(.09 if cluster==1 else 0)])
            for k in range(7):
                pos=center+rng.uniform([-.065,-.045,-.065],[.065,.045,.065])
                ripe=bool(rng.random()<.72)
                name=f'fruit_tree{id}_{cluster}_{k}'
                add(world,'geom',name=name,type='sphere',pos=fmt(pos),size='.022',rgba='.86 .035 .02 1' if ripe else '.25 .50 .035 1',contype='0',conaffinity='0')
                fruit_records.append({'name':name,'tree':id,'position':pos.tolist(),'ripe':ripe})
                add(world,'geom',type='capsule',fromto=fmt(np.r_[pos+[0,0,.02],center+[0,.04,.10]]),size='.0013',rgba='.24 .17 .05 1',contype='0',conaffinity='0')
            for k in range(22):
                pos=center+rng.uniform([-.13,-.11,-.10],[.13,.12,.17])
                add(world,'geom',name=f'leaf_{id}_{cluster}_{k}',type='ellipsoid',pos=fmt(pos),size=fmt(rng.uniform([.035,.012,.008],[.075,.027,.016])),euler=fmt(rng.uniform(-1.8,1.8,3)),rgba=fmt([.06,rng.uniform(.22,.45),.035,1]),contype='0',conaffinity='0')
                leaf_count+=1
        # A printable 300 mm tree sign; the inner 240 mm marker is measured by PnP.
        canvas=np.full((300,300),255,np.uint8)
        canvas[30:270,30:270]=cv2.aruco.generateImageMarker(dictionary,id,240)
        cv2.imwrite(str(assets/f'tree_{id}.png'),canvas)
        add(asset,'texture',name=f'tag_{id}',type='2d',file=f'tree_{id}.png')
        add(asset,'material',name=f'tag_mat_{id}',texture=f'tag_{id}',texrepeat='1 1',texuniform='false',specular='0',shininess='0',emission='.25')
        add(world,'geom',name=f'tree_sign_{id}',type='box',pos=fmt([tx,ty-.13,.70]),xyaxes='1 0 0 0 0 1',size='.15 .15 .003',material=f'tag_mat_{id}',contype='0',conaffinity='0')
    camera(world,'overview',[3,-3,3.0],np.array([0,1.6,.65]),53)
    # No added robot sensors: only the original top/wrist RGB cameras remain.
    ET.indent(root);ET.ElementTree(root).write(HERE/'scene.xml',encoding='unicode')
    # This FK model is the stage-1 robot only; it supplies camera-to-base transforms.
    config={'seed':seed,'roughness':roughness,'max_base_speed_m_s':.10,'max_yaw_speed_rad_s':.35,'wheel_radius_m':.075,'track_width_m':.348,'camera_fovy_deg':{'top':110,'wrist':100},'marker_size_m':.240,'target_standoff_m':.64,'arm_navigation_pose':{'base_yaw':0.,'shoulder_pitch':-.90,'elbow_pitch':1.50,'wrist_pitch':-.60,'wrist_roll':0.,'gripper_moving':1.5707963267948966,'lift_mid':0.,'lift_top':0.},'available_sensors':['top_rgb','wrist_rgb','existing_robot_joint_readings'],'not_added':['navigation_camera','lidar','depth_camera','IMU'],'navigation_scope':'Marker-assisted RGB visual servo; not natural-feature SLAM or general obstacle avoidance','dynamics_scope':'6-DOF free base; four driven tire-contact cylinders; estimated friction, torque and inertia; rigid chassis without suspension or deformable soil','fruits':len(fruit_records),'leaves':leaf_count,'IL_policy':'not implemented; reserved interface only'}
    (HERE/'config.json').write_text(json.dumps(config,indent=2))
    (HERE/'evaluation_scene_only.json').write_text(json.dumps({'trees':[{'id':i,'position':[tx,ty]} for i,tx,ty in trees],'fruits':fruit_records,'terrain_height_range_m':[float(h.min()),float(h.max())]},indent=2))
    print(json.dumps({'scene':str(HERE/'scene.xml'),'free_base':True,'fruits':len(fruit_records),'leaves':leaf_count,'height_range_mm':[h.min()*1000,h.max()*1000],'extra_robot_sensors':False},indent=2))

if __name__=='__main__':main()
