"""Build a metric MJCF from the V9 CAD and its recorded joint axes."""
from __future__ import annotations
import copy
import json
from pathlib import Path
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation
from fusion_appearance import prepare_gripper_assets
from lift import LiftLimits

HERE=Path(__file__).resolve().parent
CAD=HERE.parents[1]/'fusion/mobile_picker/integration'
COLORS={'metal':(.55,.60,.64,1),'black':(.075,.085,.10,1),'rubber':(.045,.052,.06,1),
        'arm':(.60,.65,.64,1),'teal':(.035,.43,.53,1),'green':(.08,.39,.22,1),
        'battery':(.88,.32,.035,1),'purple':(.40,.22,.51,1)}
ARM=['base_yaw','shoulder_pitch','elbow_pitch','wrist_pitch','wrist_roll','gripper_moving']

def fmt(v):return ' '.join(f'{float(x):.9g}' for x in v)
def sub(p,tag,**kw):return ET.SubElement(p,tag,{k:str(v) for k,v in kw.items()})

def camera(parent,name,pos,direction,fovy=95):
    z=-np.array(direction,dtype=float);z/=np.linalg.norm(z)
    x=np.cross([0,0,1],z)
    if np.linalg.norm(x)<1e-5:x=np.array([1.,0,0])
    x/=np.linalg.norm(x); y=np.cross(z,x)
    return sub(parent,'camera',name=name,pos=fmt(pos),xyaxes=fmt(np.r_[x,y]),fovy=fovy)

def main(seed=42):
    manifest=json.loads((HERE/'assets/cad_manifest.json').read_text())
    gripper_appearance=prepare_gripper_assets()
    joints={j['name']:j for j in json.loads((CAD/'current_state.json').read_text())['joints']}
    m=ET.Element('mujoco',model='PingTi_V9_mobile_orchard')
    sub(m,'compiler',angle='radian',meshdir='assets',autolimits='true',inertiafromgeom='false')
    sub(m,'option',timestep='.005',integrator='implicitfast',gravity='0 0 -9.81',iterations='50',cone='elliptic')
    vis=sub(m,'visual');sub(vis,'global',offwidth='1280',offheight='960')
    sub(vis,'quality',shadowsize='2048',offsamples='2')
    sub(vis,'headlight',ambient='.20 .20 .20',diffuse='.22 .22 .22',specular='.06 .06 .06')
    asset=sub(m,'asset')
    sub(asset,'texture',type='skybox',builtin='gradient',rgb1='.44 .65 .84',rgb2='.85 .91 .94',width='512',height='3072')
    sub(asset,'texture',name='soil',type='2d',builtin='checker',rgb1='.24 .30 .16',rgb2='.27 .33 .18',width='256',height='256')
    sub(asset,'material',name='soil_mat',texture='soil',texrepeat='10 10',reflectance='0')
    for n,c in COLORS.items():sub(asset,'material',name=n,rgba=fmt(c),specular='.2',shininess='.2')
    for n,mat in gripper_appearance['materials'].items():
        sub(asset,'material',name=n,rgba=fmt(mat['rgba']),specular=mat['specular'],shininess=mat['shininess'])
    for x in manifest['meshes']:sub(asset,'mesh',name=x['file'][:-4],file=x['file'],maxhullvert='64')
    for x in gripper_appearance['meshes']:sub(asset,'mesh',name=x['file'][:-4],file=x['file'],maxhullvert='64')
    world=sub(m,'worldbody')
    sub(world,'light',name='sun',pos='-2 -1 5',dir='.2 .3 -1',directional='true',diffuse='.65 .62 .56',ambient='.18 .18 .18')
    sub(world,'geom',name='ground',type='plane',size='6 6 .1',material='soil_mat',contype='4',conaffinity='3',friction='.9 .01 .001')
    base=sub(world,'body',name='mobile_base')
    sub(base,'inertial',pos='0 0 .17',mass='30',diaginertia='1.2 1.2 1.6')
    for n,ax,typ in [('base_x','1 0 0','slide'),('base_y','0 1 0','slide'),('base_heading','0 0 1','hinge')]:
        sub(base,'joint',name=n,type=typ,axis=ax,limited='false',damping='30' if typ=='slide' else '10')
    sub(base,'geom',name='chassis_collision',type='box',pos='0 0 .13',size='.16 .18 .065',rgba='.1 .1 .1 0',contype='1',conaffinity='6')
    groups={'fixed':(base,np.zeros(3))}
    mid=sub(base,'body',name='lift_middle');sub(mid,'joint',name='lift_mid',type='slide',axis='0 0 1',range='0 .15',damping='80')
    sub(mid,'inertial',pos='0 0 .45',mass='1',diaginertia='.02 .02 .01');groups['lift_mid']=(mid,np.zeros(3))
    top=sub(mid,'body',name='lift_platform');sub(top,'joint',name='lift_top',type='slide',axis='0 0 1',range='0 .15',damping='80')
    sub(top,'inertial',pos='0 0 .67',mass='1.7',diaginertia='.05 .05 .025');groups['lift_top']=(top,np.zeros(3))
    arm_base=sub(top,'body',name='arm_base');groups['arm_base']=(arm_base,np.zeros(3))
    parent=arm_base;prev=np.zeros(3)
    specs=[('yaw','base_yaw',.13),('shoulder','shoulder_pitch',.25),('elbow','elbow_pitch',.22),('wrist','wrist_pitch',.10),('roll','wrist_roll',.12),('jaw','gripper_moving',.03)]
    pivots={}
    for group,jname,mass in specs:
        j=joints[jname];p=np.array(j['origin_mm'])/1000;pivots[group]=p
        body=sub(parent,'body',name=group,pos=fmt(p-prev))
        lim=j['limits']; limits=[lim['min'],lim['max']] if lim['max_enabled'] else [-np.pi,np.pi]
        sub(body,'joint',name=jname,type='hinge',axis=fmt(j['axis']),range=fmt(limits),damping='.25',armature='.008')
        sub(body,'inertial',pos='0 0 0',mass=mass,diaginertia=fmt([max(.0001,mass*.006)]*3))
        groups[group]=(body,p);parent=body;prev=p
    for x in manifest['meshes']:
        group=x['group']
        if group in ['roll','jaw']:continue
        if group.startswith('wheel_'):
            if group not in groups:
                bb=np.array(x['bounds_m']);p=bb.mean(axis=0)
                b=sub(base,'body',name=group,pos=fmt(p));sub(b,'joint',name=group,type='hinge',axis='1 0 0',limited='false',damping='.05')
                sub(b,'inertial',pos='0 0 0',mass='.3',diaginertia='.001 .001 .001');groups[group]=(b,p)
        body,p=groups[group]
        sub(body,'geom',name='visual_'+x['file'][:-4],type='mesh',mesh=x['file'][:-4],pos=fmt(-p),material=x['color'],contype='0',conaffinity='0',group='2')
    for x in gripper_appearance['meshes']:
        body,p=groups[x['group']]
        sub(body,'geom',name=x['geom'],type='mesh',mesh=x['file'][:-4],pos=fmt(-p),material=x['material'],contype='0',conaffinity='0',group='2')
    # Simple collision bodies, separate from detailed visual CAD; no convex hull across the gripper gap.
    def capsule(group,name,a,b,r,rgba='.3 .3 .3 0'):
        body,p=groups[group];sub(body,'geom',name=name,type='capsule',fromto=fmt(np.r_[np.array(a)-p,np.array(b)-p]),size=r,rgba=rgba,contype='1',conaffinity='6',friction='1.4 .02 .002',solref='.012 1')
    capsule('shoulder','upper_arm_collision',pivots['shoulder'],pivots['elbow'],.019)
    capsule('elbow','forearm_collision',pivots['elbow'],pivots['wrist'],.021)
    capsule('wrist','wrist_collision',pivots['wrist'],pivots['roll'],.018)
    # Contact patches are fitted to the native STL's actual inner faces. The
    # previous patches at Z=.987 were below the fingers and were not faithful.
    # Fixed inner plane X=.00807055; moving inner plane X=-.01654892 at CAD q=0.
    # The 3.5 mm capsule radius stays within the printed finger material.
    capsule('roll','fixed_finger_pad',[.01157055,.493,1.00150],[.01157055,.507,1.00150],.0035)
    capsule('jaw','moving_finger_pad',[-.02004892,.494,1.00204],[-.02004892,.507,1.00204],.0035)
    # TCP lies in the jaw gap, not at the servo output-horn reference.
    tcp=np.array([-.01393,.5035,1.00177]);sub(groups['roll'][0],'site',name='tcp',pos=fmt(tcp-pivots['roll']),size='.003',rgba='1 .9 .1 0')
    fwd=np.array([0,1.,0]);sub(groups['roll'][0],'site',name='tool_forward',pos=fmt(tcp+fwd*.04-pivots['roll']),size='.002',rgba='1 1 0 0')
    sub(groups['roll'][0],'site',name='tool_right',pos=fmt(tcp+np.array([.04,0,0])-pivots['roll']),size='.002',rgba='1 1 0 0')
    camera(top,'top',[0,-.032,1.172],[0,.4226182617,-.906307787],110)
    records=json.loads((CAD/'arm_camera_interfaces.json').read_text())['occurrences']
    wg=np.array(next(o for o in records if o['name'].endswith('+gripper_mount:1'))['transform']).reshape(4,4);wg[:3,3]*=.01
    placement=np.array(json.loads((CAD/'plugin_fit_check.json').read_text())['transform_gripper_from_plug_cm']).reshape(4,4);placement[:3,3]*=.01
    n=np.array([-.906307787,-.422618262,0]);cm=np.eye(4);cm[:3,:3]=np.array([[0,-.422618262,n[0]],[0,.906307787,n[1]],[1,0,0]])
    cm[:3,3]=np.array([-25.82249868,-70.94566003,37.83553510])/1000
    cam=wg@placement@cm;eye=(cam@np.array([0,0,-.0114,1]))[:3]
    camera(groups['roll'][0],'wrist',eye-pivots['roll'],-cam[:3,2],100)
    act=sub(m,'actuator')
    for n in ['base_x','base_y','base_heading']:sub(act,'velocity',name=n,joint=n,kv='500' if n!='base_heading' else '100',forcerange='-180 180')
    for n in ['lift_mid','lift_top']:sub(act,'position',name=n,joint=n,kp='5000',kv='250',ctrlrange='0 .15',forcerange='-250 250')
    for n in ARM:sub(act,'position',name=n,joint=n,kp='100' if n!='gripper_moving' else '5',kv='8' if n!='gripper_moving' else '.4',forcerange='-6.7 6.7' if n in ['shoulder_pitch','elbow_pitch'] else '-3.35 3.35')
    for g in groups:
        if g.startswith('wheel_'):sub(act,'velocity',name=g,joint=g,kv='1',forcerange='-1 1')
    # An isolated robot-only model is all the IK code can access.
    kin=copy.deepcopy(m);kw=kin.find('worldbody')
    for e in list(kw):
        if e.get('name')!='mobile_base':kw.remove(e)
    ET.indent(kin);ET.ElementTree(kin).write(HERE/'robot_kinematics.xml',encoding='unicode')
    rng=np.random.default_rng(seed)
    target=np.array([rng.uniform(-.035,.035),rng.uniform(1.10,1.20),rng.uniform(.89,.95)])
    basket=np.array([.43,.67,.60]);radius=.022
    # Orchard context: collidable wood, sparse noncolliding foliage, multiple trees.
    for ti,(x,y) in enumerate([(0,1.48),(-1.3,1.55),(1.3,1.55),(-1.3,3.0),(1.3,3.0)]):
        sub(world,'geom',name=f'trunk_{ti}',type='cylinder',pos=fmt([x,y,.67]),size='.045 .67',rgba='.29 .16 .075 1',contype='4',conaffinity='3')
        for bi,sg in enumerate([-1,1]):
            sub(world,'geom',name=f'branch_{ti}_{bi}',type='capsule',fromto=fmt([x,y,.82,x+sg*.25,y-.20,1.08]),size='.014',rgba='.34 .21 .10 1',contype='4',conaffinity='3')
        for li in range(14):
            q=np.array([x,y,1.20])+rng.uniform([-.30,-.10,-.12],[.30,.23,.28])
            sub(world,'geom',type='ellipsoid',pos=fmt(q),size=fmt(rng.uniform([.08,.06,.045],[.14,.10,.08])),rgba=fmt([.10,rng.uniform(.30,.48),.08,1]),contype='0',conaffinity='0')
    # Visible branch/stem connects the sampled fruit; it is generated by the environment, never the policy.
    anchor=target+np.array([0,.11,.11])
    sub(world,'geom',name='fruit_branch',type='capsule',fromto=fmt(np.r_[[0,1.48,.98],anchor]),size='.010',rgba='.35 .20 .08 1',contype='4',conaffinity='3')
    sub(world,'geom',name='stem_visual',type='capsule',fromto=fmt(np.r_[target+[0,0,.025],anchor]),size='.002',rgba='.38 .24 .08 1',contype='0',conaffinity='0')
    fruit=sub(world,'body',name='fruit_0',pos=fmt(target));sub(fruit,'freejoint',name='fruit_free')
    sub(fruit,'inertial',pos='0 0 0',mass='.065',diaginertia='.000013 .000013 .000013')
    sub(fruit,'geom',name='fruit_skin',type='sphere',size=radius,rgba='.86 .025 .018 1',contype='2',conaffinity='5',friction='1.5 .02 .002',solref='.015 1')
    sub(fruit,'geom',name='calyx',type='ellipsoid',pos='0 0 .021',size='.004 .004 .0015',rgba='.18 .12 .025 1',contype='0',conaffinity='0')
    # Bin on a low stand; its rim is blue and its dimensions are a public object prior.
    bx,by,bz=basket; sx,sy=.17,.15; floor=bz-.20
    sub(world,'geom',name='basket_floor',type='box',pos=fmt([bx,by,floor]),size=fmt([sx,sy,.012]),rgba='.06 .20 .64 1',contype='4',conaffinity='3')
    for side in [-1,1]:
        sub(world,'geom',name=f'basket_x{side}',type='box',pos=fmt([bx+side*sx,by,(floor+bz)/2]),size=fmt([.009,sy,(bz-floor)/2]),rgba='.045 .24 .85 1',contype='4',conaffinity='3')
        sub(world,'geom',name=f'basket_y{side}',type='box',pos=fmt([bx,by+side*sy,(floor+bz)/2]),size=fmt([sx,.009,(bz-floor)/2]),rgba='.045 .24 .85 1',contype='4',conaffinity='3')
        for side2 in [-1,1]:
            sub(world,'geom',type='cylinder',pos=fmt([bx+side*.13,by+side2*.11,floor/2]),size=fmt([.014,floor/2]),rgba='.32 .34 .36 1',contype='4',conaffinity='3')
    eq=sub(m,'equality')
    sub(eq,'weld',name='stem_attachment',body1='fruit_0',anchor=fmt(target),solref='.02 1',solimp='.95 .99 .001')
    sub(eq,'weld',name='grasp_assist',body1='roll',body2='fruit_0',active='false',solref='.02 1')
    camera(world,'overview',[1.7,-1.5,1.7],np.array([0,.70,.72])-np.array([1.7,-1.5,1.7]),46)
    ET.indent(m);ET.ElementTree(m).write(HERE/'orchard.xml',encoding='unicode')
    cfg={'seed':seed,'camera_resolution':[640,480],'fps':20,'fruit_radius_prior_m':radius,'basket_rim_height_prior_m':float(bz),
         'robot_source':'Fusion V9 STEP, original CAD joint axes','camera_module_mm':[32,32],
         'camera_fovy_deg':{'top':110,'wrist':100},'optics':'Assumed pinhole intrinsics; not measured lens calibration',
         'wrist_optical_center_cad_m':eye.tolist(),'tcp_cad_m':tcp.tolist(),
         'gripper_opening':'Nominal 0..100 percent maps linearly to raw CAD -12..90 degrees; not measured physical aperture',
         'finger_collision_patches':'Invisible; inner-face contact patches fitted to the V9 native finger STL; CAD geometry remains visible',
         'gripper_appearance':'Source Fusion STEP per-body materials, translated with native-view appearance fit; see assets/fusion_gripper_materials.json; approximate satin/painted response',
         'lift_motion_limits':LiftLimits().to_dict(),
         'dynamics':'Estimated inertias, planar flat-ground base, two coupled 150 mm lift stages; no tire slip model',
         'grasp':'Contact-gated weld assist, no object teleportation; stem releases only under measured constraint load during pull'}
    (HERE/'config.json').write_text(json.dumps(cfg,indent=2))
    # This private evaluation file is intentionally never imported/read by the controller.
    (HERE/'scene_evaluation_only.json').write_text(json.dumps({'fruit_initial':target.tolist(),'basket_center_rim':basket.tolist(),'seed':seed},indent=2))
    print('Scene built; source CAD joints:',ARM)

if __name__=='__main__':
    import argparse
    p=argparse.ArgumentParser();p.add_argument('--seed',type=int,default=42);main(p.parse_args().seed)
