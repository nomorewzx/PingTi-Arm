"""Marker-free row orchard, preserving all stage-1 and stage-2 artifacts."""
import json
from pathlib import Path
import xml.etree.ElementTree as ET
import cv2
import numpy as np

HERE=Path(__file__).resolve().parent
PARENT=HERE.parent

def add(parent,tag,**kw):return ET.SubElement(parent,tag,{k:str(v) for k,v in kw.items()})
def fmt(v):return ' '.join(f'{x:.9g}' for x in v)
def camera(parent,name,eye,target,fovy):
    z=np.asarray(eye,dtype=float)-target;z/=np.linalg.norm(z)
    x=np.cross([0,0,1],z);x/=np.linalg.norm(x)
    add(parent,'camera',name=name,pos=fmt(eye),xyaxes=fmt(np.r_[x,np.cross(z,x)]),fovy=fovy)

def main(seed=19):
    assets=HERE/'assets';assets.mkdir(parents=True,exist_ok=True)
    rng=np.random.default_rng(seed)
    root=ET.parse(PARENT/'robot_kinematics.xml').getroot();root.set('model','marker_free_row_orchard')
    compiler=root.find('compiler');compiler.set('meshdir',str(PARENT/'assets'));compiler.set('texturedir',str(assets))
    root.find('option').set('timestep','.005');root.find('option').set('iterations','80')
    world=root.find('worldbody');base=world.find('body[@name="mobile_base"]')
    for j in list(base.findall('joint')):base.remove(j)
    add(base,'freejoint',name='base_free');base.set('pos','0 0 .06')
    actuators=root.find('actuator')
    for a in list(actuators):
        if a.get('name') in ['base_x','base_y','base_heading']:actuators.remove(a)
    for w in [b for b in base.findall('body') if b.get('name','').startswith('wheel_')]:
        w.find('joint').set('damping','.02')
        add(w,'geom',name=w.get('name')+'_contact',type='cylinder',size='.075 .024',quat='.707106781 0 .707106781 0',rgba='.08 .08 .08 0',contype='1',conaffinity='4',condim='6',friction='.65 .005 .0001',solref='.015 1')
        a=next(a for a in actuators if a.get('name')==w.get('name'));a.tag='motor';a.attrib.pop('kv',None);a.set('ctrlrange','-5 5');a.set('forcerange','-5 5')
    asset=root.find('asset')
    # A shared natural bark texture, not an instance-specific code or landmark.
    noise=rng.normal(size=(512,256));noise=cv2.GaussianBlur(noise,(3,15),0)
    yy,xx=np.mgrid[:512,:256];grain=np.sin(xx*.31+2*np.sin(yy*.014))+noise*4
    bark=np.clip(np.array([108,70,39])+grain[...,None]*np.array([10,7,4]),0,255).astype(np.uint8)
    for _ in range(38):
        cx,cy=int(rng.integers(0,256)),int(rng.integers(0,512))
        cv2.ellipse(bark,(cx,cy),(int(rng.integers(2,6)),int(rng.integers(7,19))),0,0,360,(67,43,24),1)
    cv2.imwrite(str(assets/'bark.png'),cv2.cvtColor(bark,cv2.COLOR_RGB2BGR))
    add(asset,'texture',name='natural_bark',type='2d',file='bark.png')
    add(asset,'material',name='bark',texture='natural_bark',texrepeat='2 2',texuniform='false',specular='.03',shininess='.03')
    # Muted grass / soil texture has no checkerboard or artificial visual marks.
    n=rng.normal(size=(768,768));n=cv2.GaussianBlur(n,(0,0),3)
    n=n/(n.std()+1e-8)
    soil=np.clip(np.array([100,104,74])+n[...,None]*np.array([9,10,7]),0,255).astype(np.uint8)
    for _ in range(9000):
        x,y=rng.integers(0,768,2);soil[y,x]=[76,83,59]
    cv2.imwrite(str(assets/'soil.png'),cv2.cvtColor(soil,cv2.COLOR_RGB2BGR))
    add(asset,'texture',name='natural_ground',type='2d',file='soil.png')
    add(asset,'material',name='orchard_soil',texture='natural_ground',texrepeat='5 5',texuniform='false',specular='0')
    add(world,'light',pos='-3 -3 7',dir='.3 .2 -1',directional='true',diffuse='.75 .72 .65',ambient='.22 .22 .22')
    # 50-mm grid, approximately 75-mm peak-to-valley, smooth terrain plus ruts.
    xs=np.linspace(-6,6,241);ys=np.linspace(-3,12,301);x,y=np.meshgrid(xs,ys)
    raw=.010*np.sin(5*y+1.2*x)+.008*np.sin(7*x-2.1*y)+.017*np.sin(1.8*x+1.7*y)
    raw+=.024*np.exp(-((x-.30)/.35)**2-((y-.85)/.34)**2)
    raw-=.014*np.exp(-((x+.25)/.20)**2-((y-1.25)/.8)**2)
    raw*=np.clip((y+.15)/.45,0,1)
    lo,hi=float(raw.min()),float(raw.max());span=hi-lo
    # MuJoCo flips PNG heightfields vertically. Flip here to retain world-y order.
    cv2.imwrite(str(assets/'terrain.png'),np.flipud(np.rint((raw-lo)/span*65535).astype(np.uint16)))
    add(asset,'hfield',name='orchard_terrain',file=str(assets/'terrain.png'),size=f'6 7.5 {span} .1')
    add(world,'geom',name='terrain',type='hfield',hfield='orchard_terrain',pos=f'0 4.5 {lo}',material='orchard_soil',contype='4',conaffinity='1',condim='6',friction='.65 .005 .0001')
    trees=[];fruit=[];leaves=0
    # 3 rows x 4 columns, 3.6-m rows / 2.2-m in-row spacing.
    for row,ty in enumerate([1.8,5.4,9.0]):
        for col,tx in enumerate([-3.3,-1.1,1.1,3.3]):
            ident=f'r{row+1}c{col+1}';trees.append({'evaluation_id':ident,'position':[tx,ty]})
            trunk_top=np.array([tx+rng.uniform(-.045,.045),ty+rng.uniform(-.03,.03),2.05+rng.uniform(-.12,.12)])
            add(world,'geom',name=ident+'_trunk',type='capsule',fromto=fmt([tx,ty,0,*trunk_top]),size='.045',material='bark',contype='4',conaffinity='1')
            for branch in range(4):
                side=(-1)**branch;z=.87+branch*.18
                center=np.array([tx+side*rng.uniform(.22,.43),ty+rng.uniform(-.18,.12),z+.20])
                joint=np.array([tx,ty,z])
                add(world,'geom',name=f'{ident}_branch_{branch}',type='capsule',fromto=fmt(np.r_[joint,center+[0,.05,.12]]),size='.013',material='bark',contype='4',conaffinity='1')
                for k in range(8):
                    pos=center+rng.uniform([-.10,-.075,-.10],[.10,.075,.10]);ripe=bool(rng.random()<.76)
                    name=f'{ident}_fruit_{branch}_{k}'
                    add(world,'geom',name=name,type='sphere',pos=fmt(pos),size=str(rng.uniform(.025,.034)),rgba=fmt([rng.uniform(.65,.90),.045,.025,1]) if ripe else '.32 .48 .055 1',contype='0',conaffinity='0')
                    fruit.append({'name':name,'tree':ident,'position':pos.tolist(),'ripe':ripe})
                    add(world,'geom',type='capsule',fromto=fmt(np.r_[pos+[0,0,.025],center+[0,.035,.16]]),size='.0014',rgba='.25 .20 .08 1',contype='0',conaffinity='0')
                for k in range(30):
                    pos=center+rng.uniform([-.18,-.14,-.14],[.18,.14,.21])
                    add(world,'geom',name=f'{ident}_leaf_{branch}_{k}',type='ellipsoid',pos=fmt(pos),size=fmt(rng.uniform([.038,.012,.007],[.085,.032,.016])),euler=fmt(rng.uniform(-2.5,2.5,3)),rgba=fmt([rng.uniform(.045,.11),rng.uniform(.22,.42),.035,1]),contype='0',conaffinity='0');leaves+=1
    camera(world,'overview',[8,-8,8],np.array([0,4.0,.5]),51)
    ET.indent(root);ET.ElementTree(root).write(HERE/'scene.xml',encoding='unicode')
    cfg={'seed':seed,'max_base_speed_m_s':.10,'max_yaw_speed_rad_s':.35,'wheel_radius_m':.075,'track_width_m':.348,'camera_fovy_deg':{'top':110,'wrist':100},'target_standoff_m':1.05,'arm_navigation_pose':{'base_yaw':0.,'shoulder_pitch':-.90,'elbow_pitch':1.50,'wrist_pitch':-1.00,'wrist_roll':0.,'gripper_moving':1.5707963267948966,'lift_mid':0.,'lift_top':0.},'arm_observation_speed_rad_s':.25,'arm_observation_accel_rad_s2':.50,'available_environment_observations':['top_rgb','wrist_rgb'],'robot_feedback':'Existing joint readings only for camera FK / motor servo','IL_policy_implemented':False,'navigation_scope':'Natural RGB bark / branching / trunk features, calibrated two-view triangulation and local visual servo; no supplied tree map or artificial signs','dynamics_scope':'6-DOF contact-driven rigid chassis, estimated inertia/friction/5-Nm motor caps, no suspension/soil deformation'}
    (HERE/'config.json').write_text(json.dumps(cfg,indent=2))
    (HERE/'evaluation_scene_only.json').write_text(json.dumps({'rows':3,'columns':4,'row_spacing_m':3.6,'in_row_spacing_m':2.2,'trees':trees,'fruits':fruit,'leaf_count':leaves,'terrain_height_range_m':[lo,hi]},indent=2))
    print(json.dumps({'rows':3,'columns':4,'fruit':len(fruit),'leaves':leaves,'terrain_range_mm':[lo*1000,hi*1000]},indent=2))

if __name__=='__main__':main()
