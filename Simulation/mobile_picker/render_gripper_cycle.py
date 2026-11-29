"""Enlarged side/top jaw inspection with continuous actuator setpoints."""
import json
from pathlib import Path
import xml.etree.ElementTree as ET
import cv2
import mujoco
import numpy as np
from gripper import opening_to_cad,cad_to_opening,OpeningTrajectory
from run import Video

HERE=Path(__file__).resolve().parent
OUT=HERE/'outputs/gripper_fusion_materials'

def main():
    OUT.mkdir(parents=True,exist_ok=True)
    xml=ET.parse(HERE/'robot_kinematics.xml');root=xml.getroot()
    root.find('compiler').set('meshdir',str(HERE/'assets'))
    for tex in root.findall('./asset/texture'):
        if tex.get('type')=='skybox':tex.set('rgb1','.98 .98 .98');tex.set('rgb2','.98 .98 .98')
    head=root.find('./visual/headlight');head.set('ambient','.58 .58 .58');head.set('diffuse','.45 .45 .45');head.set('specular','.04 .04 .04')
    ET.SubElement(root.find('worldbody'),'light',pos='0 .5 1.5',dir='0 0 -1',diffuse='.08 .08 .08')
    # Exactly the native Fusion audit camera extrinsics and 200 x 160 mm span.
    ET.SubElement(root.find('worldbody'),'camera',name='fusion_side',pos='.280 .473 1.034',xyaxes='0 1 0 0 0 1',orthographic='true',fovy='.16')
    ET.SubElement(root.find('worldbody'),'camera',name='fusion_top',pos='-.036 .473 1.35',xyaxes='1 0 0 0 1 0',orthographic='true',fovy='.16')
    m=mujoco.MjModel.from_xml_string(ET.tostring(root,encoding='unicode'));d=mujoco.MjData(m)
    for i in range(m.ngeom):
        n=m.geom(i).name
        if not n.startswith(('visual_roll_','visual_jaw_')):m.geom_group[i]=5
    opt=mujoco.MjvOption();opt.geomgroup[5]=0
    # Drive the real joint actuator through one unloaded close/open cycle.
    j=m.joint('gripper_moving').id;addr=m.jnt_qposadr[j]
    d.qpos[addr]=opening_to_cad(100);mujoco.mj_forward(m,d)
    fixed_q=d.qpos.copy();act=m.actuator('gripper_moving').id
    fps=20;profile=OpeningTrajectory(initial=100,duration=4.)
    width=800;height=640
    videos={'side_top':Video(OUT/'side_top.mp4',width*2,height,fps),
            'side':Video(OUT/'side.mp4',width,height,fps),'top':Video(OUT/'top.mp4',width,height,fps)}
    trace=[];snapshots={}
    with mujoco.Renderer(m,height=height,width=width) as renderer:
        try:
            for frame in range(241):
                t=frame/fps
                command=profile.command(100. if t<1 or t>=7 else 0.,t)
                while d.time<t-1e-8:
                    d.ctrl[act]=opening_to_cad(profile.value(float(d.time)))
                    d.qfrc_applied[:]=d.qfrc_bias
                    mujoco.mj_step(m,d)
                    # This diagnostic fixture holds the arm stationary.
                    for k in range(m.nq):
                        if k!=addr:d.qpos[k]=fixed_q[k]
                    for k in range(m.nv):
                        if k!=m.jnt_dofadr[j]:d.qvel[k]=0
                    mujoco.mj_forward(m,d)
                images=[]
                actual=cad_to_opening(d.qpos[addr])
                for camera,name in [('fusion_side','SIDE VIEW'),('fusion_top','TOP VIEW')]:
                    renderer.update_scene(d,camera=camera,scene_option=opt);image=renderer.render().copy()
                    cv2.rectangle(image,(0,0),(width,74),(15,23,30),-1)
                    cv2.putText(image,name+' | FUSION MATERIALS / MATCHED CAMERA',(12,22),cv2.FONT_HERSHEY_SIMPLEX,.50,(245,245,245),1,cv2.LINE_AA)
                    cv2.putText(image,f't={t:05.2f}s command {command:5.1f}% actual {cad_to_opening(d.qpos[addr]):5.1f}%',(12,46),cv2.FONT_HERSHEY_SIMPLEX,.51,(255,205,100),1,cv2.LINE_AA)
                    cv2.putText(image,'Unloaded | 0%=CAD closed, 100%=CAD open',(12,65),cv2.FONT_HERSHEY_SIMPLEX,.40,(220,225,230),1,cv2.LINE_AA)
                    cv2.rectangle(image,(30,600),(width-30,616),(55,65,75),-1)
                    cv2.rectangle(image,(30,600),(30+int((width-60)*command/100),616),(40,185,210),-1)
                    for pct in [0,25,50,75,100]:
                        x=30+int((width-60)*pct/100);cv2.line(image,(x,597),(x,619),(220,225,230),1)
                        cv2.putText(image,str(pct),(max(4,x-12),636),cv2.FONT_HERSHEY_SIMPLEX,.35,(240,240,240),1,cv2.LINE_AA)
                    images.append(image)
                board=np.hstack(images)
                videos['side_top'].write(board);videos['side'].write(images[0]);videos['top'].write(images[1])
                trace.append({'frame':frame,'time':t,'command_opening_pct':command,'actual_opening_pct':cad_to_opening(d.qpos[addr]),'raw_angle_deg':float(np.rad2deg(d.qpos[addr]))})
                for pct in [0,25,50,75,100]:
                    if 1<=t<=6.5 and abs(actual-pct)<snapshots.get(pct,(1e9,None))[0]:snapshots[pct]=(abs(actual-pct),board.copy())
            stills=[]
            for pct,(_,im) in sorted(snapshots.items(),reverse=True):
                cv2.imwrite(str(OUT/f'opening_{pct:03d}.png'),cv2.cvtColor(im,cv2.COLOR_RGB2BGR));stills.append(cv2.resize(im,(1200,480)))
            cv2.imwrite(str(OUT/'opening_sequence.png'),cv2.cvtColor(np.vstack(stills),cv2.COLOR_RGB2BGR))
        finally:
            for video in videos.values():video.close()
    commands=np.array([x['command_opening_pct'] for x in trace])
    assert len(set(np.round(commands,5)))>75
    assert np.max(np.abs(np.diff(commands)))<2.35
    assert abs(trace[120]['actual_opening_pct'])<.5
    assert abs(trace[-1]['actual_opening_pct']-100)<.5
    (OUT/'opening_trace.json').write_text(json.dumps(trace,indent=2))
    result={'frames':len(trace),'fps':fps,'duration_s':len(trace)/fps,'views':['side orthographic','top orthographic'],'same_state_rendering':True,'trajectory':'100 hold; four-second quintic close; two-second closed hold; four-second quintic open; one-second open hold','unique_command_values':len(set(np.round(commands,5))),'maximum_frame_command_change_pct':float(np.max(np.abs(np.diff(commands)))),'actuator_driven':True,'stationary_arm_fixture':True,'not_hardware_gap_calibration':True}
    result['fusion_camera_match']={'side_eye_m':[.280,.473,1.034],'top_eye_m':[-.036,.473,1.35],'lookat_m':[-.036,.473,1.034],'orthographic_span_m':[.20,.16],'frame_size_px':[width,height]}
    result['material_source']='assets/fusion_gripper_materials.json'
    result['snapshot_selection']='Nearest actual opening, not nearest command value'
    (OUT/'validation.json').write_text(json.dumps(result,indent=2));print(json.dumps(result,indent=2))

if __name__=='__main__':main()
