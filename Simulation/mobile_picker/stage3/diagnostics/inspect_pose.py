"""Read-only pose review; no changes to canonical scene or recordings."""
import json,sys,xml.etree.ElementTree as ET
from pathlib import Path
import cv2,mujoco,numpy as np
HERE=Path(__file__).resolve().parent
ROOT=HERE.parent.parent
cfg=json.loads((HERE.parent/'config.json').read_text())
manifest=json.loads((ROOT/'assets/cad_manifest.json').read_text())
parts=[p for p in manifest['parts'] if '+2020相机立杆_L500:' in p['name']]
xml=ET.parse(ROOT/'robot_kinematics.xml').getroot();xml.find('compiler').set('meshdir',str(ROOT/'assets'))
world=xml.find('worldbody');platform=world.find('.//body[@name="lift_platform"]')
boxes=[]
for i,p in enumerate(parts):
    low,high=np.array(p['bounds_mm'])/1000;center=(low+high)/2;half=(high-low)/2
    name=f'diagnostic_mast_{i}'
    ET.SubElement(platform,'geom',name=name,type='box',pos=' '.join(map(str,center)),size=' '.join(map(str,half)),rgba='1 0 0 0',contype='0',conaffinity='0')
    boxes.append((name,low,high))
ET.SubElement(world,'geom',type='plane',size='2 2 .01',rgba='.72 .75 .76 1',contype='0',conaffinity='0')
ET.SubElement(world,'light',pos='2 2 3',directional='true',dir='-1 -1 -1',diffuse='.8 .8 .8',ambient='.3 .3 .3')
def camera(name,eye,target):
    z=np.array(eye)-target;z/=np.linalg.norm(z);x=np.cross([0,0,1],z);x/=np.linalg.norm(x);y=np.cross(z,x)
    ET.SubElement(world,'camera',name=name,pos=' '.join(map(str,eye)),xyaxes=' '.join(map(str,np.r_[x,y])),fovy='45')
if '--zoom' in sys.argv:
    camera('diag_side',[.90,.03,1.0],np.array([0,.03,.90]));camera('diag_oblique',[.70,.80,1.10],np.array([0,.03,.90]))
else:
    camera('diag_side',[1.8,.03,1.0],np.array([0,.03,.70]));camera('diag_oblique',[1.3,1.5,1.25],np.array([0,.03,.70]))
m=mujoco.MjModel.from_xml_string(ET.tostring(xml,encoding='unicode'));d=mujoco.MjData(m)
for n,v in cfg['arm_navigation_pose'].items():d.qpos[m.jnt_qposadr[m.joint(n).id]]=v
mujoco.mj_forward(m,d)
results={'scope':'Current initial pose, robot-only FK, CAD-derived 2020 profile bar AABBs; triangle-box overlap is a geometric diagnostic, not an exact BRep/swept-motion check','angles_deg':{n:float(np.rad2deg(cfg['arm_navigation_pose'][n])) for n in ['shoulder_pitch','elbow_pitch','wrist_pitch']},'capsule_to_mast_signed_distance_mm':{},'mesh_triangle_box_overlaps':[]}
for geom in ['upper_arm_collision','forearm_collision','wrist_collision']:
    results['capsule_to_mast_signed_distance_mm'][geom]=min(mujoco.mj_geomDistance(m,d,m.geom(geom).id,m.geom(name).id,2,None) for name,_,_ in boxes)*1000

def hits_box(tri,lo,hi):
    candidate=np.all(tri.max(axis=1)>=lo,axis=1)&np.all(tri.min(axis=1)<=hi,axis=1);t=tri[candidate]
    if not len(t):return 0
    c=(lo+hi)/2;half=(hi-lo)/2;t=t-c
    original=tri[np.all(tri.max(axis=1)>=lo,axis=1)&np.all(tri.min(axis=1)<=hi,axis=1)]-c
    count=0
    for one in original:
        edges=[one[1]-one[0],one[2]-one[1],one[0]-one[2]]
        axes=[np.cross(edges[0],edges[1])]+[np.cross(edge,axis) for edge in edges for axis in np.eye(3)]
        if all((one@axis).min()<=np.abs(axis)@half+1e-10 and (one@axis).max()>=-np.abs(axis)@half-1e-10 for axis in axes):count+=1
    return count
for gid in range(m.ngeom):
    if m.geom_type[gid]!=mujoco.mjtGeom.mjGEOM_MESH:continue
    body=m.body(int(m.geom_bodyid[gid])).name
    if body not in ['yaw','shoulder','elbow','wrist','roll','jaw']:continue
    mesh=int(m.geom_dataid[gid]);a=int(m.mesh_vertadr[mesh]);b=int(m.mesh_faceadr[mesh]);nv=int(m.mesh_vertnum[mesh]);nf=int(m.mesh_facenum[mesh])
    vertices=m.mesh_vert[a:a+nv]@d.geom_xmat[gid].reshape(3,3).T+d.geom_xpos[gid]
    triangles=vertices[m.mesh_face[b:b+nf]]
    for name,lo,hi in boxes:
        hit=hits_box(triangles,lo,hi)
        if hit:results['mesh_triangle_box_overlaps'].append({'geom':m.geom(gid).name,'mast_bar':name,'triangle_count':hit})
(HERE/'initial_pose_review.json').write_text(json.dumps(results,indent=2));print(json.dumps(results,indent=2),flush=True)
if '--render' in sys.argv:
    r=mujoco.Renderer(m,height=700,width=800);panels=[]
    for name,title in [('diag_side','CURRENT INITIAL POSE / SIDE'),('diag_oblique','CURRENT INITIAL POSE / FRONT OBLIQUE')]:
        r.update_scene(d,camera=name);im=r.render().copy();cv2.putText(im,title,(20,32),cv2.FONT_HERSHEY_SIMPLEX,.60,(20,30,40),1,cv2.LINE_AA);panels.append(im)
    cv2.imwrite(str(HERE/('initial_pose_arm_closeup.png' if '--zoom' in sys.argv else 'initial_pose_closeup.png')),cv2.cvtColor(np.concatenate(panels,axis=1),cv2.COLOR_RGB2BGR));r.close()
