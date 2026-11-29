"""Offline visual diagnostic only. Replays a recorded frame; not a controller."""
import json
from pathlib import Path
import cv2
import mujoco
import numpy as np

HERE=Path(__file__).resolve().parent
OUT=HERE/'outputs/gripper_inspection'

def main():
    OUT.mkdir(exist_ok=True,parents=True)
    source=OUT/'original_model.xml'
    m=mujoco.MjModel.from_xml_path(str(source if source.exists() else HERE/'orchard.xml'));d=mujoco.MjData(m)
    r=json.loads((HERE/'outputs/first_harvest/robot_trace.json').read_text())
    truth=json.loads((HERE/'outputs/first_harvest/evaluation_truth_only.json').read_text())
    state=min(r,key=lambda x:abs(x['time']-18))
    fruit=min(truth,key=lambda x:abs(x['time']-state['time']))
    for n,v in state['joints'].items():d.qpos[m.jnt_qposadr[m.joint(n).id]]=v
    addr=m.jnt_qposadr[m.joint('fruit_free').id];d.qpos[addr:addr+3]=fruit['fruit_position'];d.eq_active[:]=0
    mujoco.mj_forward(m,d)
    result={'source_frame_time':state['time'],'gripper_cad_angle_deg':float(np.rad2deg(state['joints']['gripper_moving'])),'panels':[]}
    images=[]
    with mujoco.Renderer(m,height=720,width=960) as render:
        def capture(title,filename):
            render.update_scene(d,camera='wrist');im=render.render().copy()
            cv2.rectangle(im,(0,0),(960,36),(15,20,30),-1);cv2.putText(im,title,(14,25),cv2.FONT_HERSHEY_SIMPLEX,.65,(245,245,245),1,cv2.LINE_AA)
            cv2.imwrite(str(OUT/filename),cv2.cvtColor(im,cv2.COLOR_RGB2BGR));images.append(im)
            result['panels'].append({'title':title,'file':filename})
        capture('A: recorded geometry + visible collision pads','a_original.png')
        for n in ['fixed_finger_pad','moving_finger_pad']:m.geom_rgba[m.geom(n).id,3]=0
        capture('B: CAD only; collision pads hidden','b_cad_only.png')
        # Semantic colors distinguish the motor case from the fixed and moving fingers.
        for i in range(m.ngeom):
            n=m.geom(i).name
            color=None
            if n.startswith('visual_jaw_'):color=[1.,.70,.03,1]
            elif n.startswith('visual_roll_arm'):color=[.02,.70,.80,1]
            elif n.startswith('visual_roll_black'):color=[.85,.10,.55,1]
            if color is not None:m.geom_matid[i]=-1;m.geom_rgba[i]=color
        capture('C: moving=yellow; fixed=cyan; servo/lens=magenta','c_identified.png')
        m.geom_rgba[m.geom('fixed_finger_pad').id]=[.1,1,.1,1];m.geom_rgba[m.geom('moving_finger_pad').id]=[.1,1,.1,1]
        capture('D: collision pads additionally shown in green','d_collision_pads.png')
        render.enable_segmentation_rendering();render.update_scene(d,camera='wrist');seg=render.render()
        counts={}
        for geom_id in np.unique(seg[:,:,0]):
            if 0<=geom_id<m.ngeom:
                counts[m.geom(int(geom_id)).name]=int(np.count_nonzero(seg[:,:,0]==geom_id))
        result['visible_geometry_pixels']=counts
    sheet=np.vstack([np.hstack(images[:2]),np.hstack(images[2:])]);cv2.imwrite(str(OUT/'comparison.png'),cv2.cvtColor(sheet,cv2.COLOR_RGB2BGR))
    (OUT/'inspection.json').write_text(json.dumps(result,indent=2));print(json.dumps(result,indent=2))

if __name__=='__main__':main()
