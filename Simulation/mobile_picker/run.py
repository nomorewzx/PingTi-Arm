"""Run/record the RGB closed loop. Simulator truth stays in this environment layer.

Policy import boundary: controller.py only receives Observation (two RGB frames,
robot joint readings and robot-derived camera calibration). Evaluation truth is
written separately after control and is never passed into HarvestController.
"""
from __future__ import annotations
import argparse
import json
import math
import subprocess
import time
from pathlib import Path
import cv2
import mujoco
import numpy as np
from scipy.spatial.transform import Rotation
from controller import HarvestController,Observation
from vision import CameraFrame
from robot_kinematics import ARM
from gripper import opening_to_cad,cad_to_opening
from lift import LiftLimits,LiftTrajectory

HERE=Path(__file__).resolve().parent
ROBOT_JOINTS=['base_x','base_y','base_heading','lift_mid','lift_top']+ARM+['gripper_moving']

class Video:
    def __init__(self,path,w,h,fps):
        self.path=path
        self.process=subprocess.Popen(['ffmpeg','-y','-loglevel','error','-f','rawvideo','-pix_fmt','rgb24','-s',f'{w}x{h}','-r',str(fps),'-i','-','-an','-c:v','libx264','-preset','fast','-crf','21','-pix_fmt','yuv420p','-movflags','+faststart',str(path)],stdin=subprocess.PIPE)
    def write(self,im):self.process.stdin.write(np.ascontiguousarray(im).tobytes())
    def close(self):
        self.process.stdin.close()
        if self.process.wait()!=0:raise RuntimeError('ffmpeg encoding failed: '+str(self.path))

def label(im,name,t,phase,frame):
    im=im.copy();cv2.rectangle(im,(0,0),(im.shape[1],48),(12,20,28),-1)
    cv2.putText(im,f'{name} | t={t:05.2f}s | frame={frame}',(12,20),cv2.FONT_HERSHEY_SIMPLEX,.48,(230,239,245),1,cv2.LINE_AA)
    cv2.putText(im,phase,(12,40),cv2.FONT_HERSHEY_SIMPLEX,.50,(255,203,91),1,cv2.LINE_AA)
    return im

def main(args):
    cfg=json.loads((HERE/'config.json').read_text());out=HERE/'outputs'/args.name;out.mkdir(parents=True,exist_ok=True)
    model=mujoco.MjModel.from_xml_path(str(HERE/'orchard.xml'));data=mujoco.MjData(model)
    addresses={n:int(model.jnt_qposadr[model.joint(n).id]) for n in ROBOT_JOINTS}
    controls={model.actuator(i).name:i for i in range(model.nu)}
    own_dofs=[int(model.jnt_dofadr[model.joint(n).id]) for n in ROBOT_JOINTS]
    data.qpos[addresses['gripper_moving']]=opening_to_cad(100.)
    data.qpos[addresses['shoulder_pitch']]=.22
    data.qpos[addresses['wrist_pitch']]=-.22
    mujoco.mj_forward(model,data)
    lift_limits=LiftLimits(**cfg.get('lift_motion_limits',{}))
    policy=HarvestController(cfg['fruit_radius_prior_m'],cfg['basket_rim_height_prior_m'],lift_limits)
    lift_dofs=[int(model.jnt_dofadr[model.joint(n).id]) for n in ['lift_mid','lift_top']]
    lift_motion=LiftTrajectory(0.,0.,0.,lift_limits);lift_trace=[];lift_motions=[]
    # Environment-only attachment state. It is never included in observations.
    fruit_body=model.body('fruit_0').id;fruit_geom=model.geom('fruit_skin').id
    finger_ids={model.geom(n).id for n in ['fixed_finger_pad','moving_finger_pad']}
    stem=model.equality('stem_attachment').id;grasp=model.equality('grasp_assist').id
    roll=model.body('roll').id;tcp=model.site('tcp').id
    latched=False;detached=False;contact_time=0.;latched_at=0.;latch_tcp=None;latch_jaw=None
    physics_events=[];truth=[];robot_log=[];phase_saved=set();frames=0;recorded_frames=0;done_time=None
    fps=args.fps;w,h=640,480;substeps=round(1/fps/model.opt.timestep)
    render=mujoco.Renderer(model,height=h,width=w)
    videos={n:Video(out/f'{n}.mp4',w,h,fps) for n in ['overview','wrist','top']} if not args.no_video else {}
    combined=Video(out/'synchronized.mp4',1280,960,fps) if not args.no_video else None
    wall=time.monotonic();action=None;base_reference=np.zeros(3)
    try:
        while data.time<args.duration:
            t=float(data.time)
            q={n:float(data.qpos[a]) for n,a in addresses.items()}
            policy.kin.set_state(q)
            images={}
            for name in ['top','wrist','overview']:
                render.update_scene(data,camera=name);images[name]=render.render().copy()
            if t<args.blackout:
                images['top'][:]=0;images['wrist'][:]=0
            obs=Observation(t,q,CameraFrame(images['top'],policy.kin.camera_pose('top'),cfg['camera_fovy_deg']['top']),CameraFrame(images['wrist'],policy.kin.camera_pose('wrist'),cfg['camera_fovy_deg']['wrist']))
            action=policy.step(obs)
            if action.lift_height!=lift_motion.goal:
                lift_motion=LiftTrajectory(q['lift_mid']+q['lift_top'],action.lift_height,t,lift_limits)
                lift_motions.append({'time':t,'start_m':lift_motion.start,'goal_m':lift_motion.goal,'duration_s':lift_motion.duration})
            # Record all three views from the SAME physics state and simulation timestamp.
            annotated={n:label(im,n.upper()+' RGB' if n!='overview' else 'ORCHARD / V9 CAD',t,policy.phase,frames) for n,im in images.items()}
            board=np.zeros((960,1280,3),dtype=np.uint8)
            board[:480,:640]=annotated['overview'];board[:480,640:]=annotated['top'];board[480:,:640]=annotated['wrist']
            panel=board[480:,640:];panel[:]=[17,28,38]
            lift_velocity=float(data.qvel[lift_dofs].sum())
            lines=['VISION-DRIVEN ORCHARD PICKER','Fusion V9 geometry / MuJoCo 3.3.7','RGB observations + joint encoders','No fruit pose / depth / segmentation input','',f'Phase: {policy.phase}',f'Lift: {1000*(q["lift_mid"]+q["lift_top"]):.0f} / 300 mm',f'Lift speed: {lift_velocity*1000:.1f} / {lift_limits.max_velocity_m_s*1000:g} mm/s',f'Base travel: {q["base_y"]:.2f} m',f'CAD jaw: {cad_to_opening(q["gripper_moving"]):.0f}%  | command: {action.gripper_opening_pct:.0f}%',f'Frame: {frames}  |  t = {t:.2f} s','','32 x 32 mm camera module envelopes','Lift limits provisional; lens FOV assumed']
            for i,line in enumerate(lines):cv2.putText(panel,line,(20,35+31*i),cv2.FONT_HERSHEY_SIMPLEX,.53,(224,233,240) if i!=5 else (255,203,91),1,cv2.LINE_AA)
            if videos:
                for n,v in videos.items():v.write(annotated[n])
                combined.write(board)
            recorded_frames+=1
            if policy.phase not in phase_saved:
                phase_saved.add(policy.phase);cv2.imwrite(str(out/f'phase_{policy.phase.lower()}.png'),cv2.cvtColor(board,cv2.COLOR_RGB2BGR))
            if frames%20==0:
                robot_log.append({'time':round(t,3),'phase':policy.phase,'joints':q,'tcp':data.site_xpos[tcp].tolist(),'gripper_nominal_opening_pct':cad_to_opening(q['gripper_moving']),'action':{'forward':action.forward_speed,'yaw':action.yaw_speed,'lift':action.lift_height,'gripper_opening_pct':action.gripper_opening_pct}})
                truth.append({'time':round(t,3),'fruit_position':data.xpos[fruit_body].tolist(),'stem_active':bool(data.eq_active[stem]),'grasp_active':bool(data.eq_active[grasp])})
            if policy.phase in ['SUCCESS','FAILED']:
                if done_time is None:done_time=t
                if t-done_time>2:break
            # Differential-drive command expressed in world planar coordinates; no strafe command.
            heading=q['base_heading'];vx=-math.sin(heading)*action.forward_speed;vy=math.cos(heading)*action.forward_speed
            base_reference+=np.array([vx,vy,action.yaw_speed])/fps
            data.ctrl[controls['base_x']]=vx+4*(base_reference[0]-q['base_x'])
            data.ctrl[controls['base_y']]=vy+4*(base_reference[1]-q['base_y'])
            data.ctrl[controls['base_heading']]=action.yaw_speed+4*(base_reference[2]-heading)
            for n in ARM:
                desired=action.arm[n];now=q[n]
                data.ctrl[controls[n]]=now+np.clip(desired-now,-.65/fps,.65/fps)
            data.ctrl[controls['gripper_moving']]=opening_to_cad(action.gripper_opening_pct)
            if latched and action.gripper_opening_pct<5:
                data.ctrl[controls['gripper_moving']]=latch_jaw-.004
            for n in controls:
                if n.startswith('wheel_'):
                    sign=1 if '_r_' in n else -1
                    data.ctrl[controls[n]]=-(action.forward_speed+sign*.16*action.yaw_speed)/.076
            for _ in range(substeps):
                reference=lift_motion.sample(float(data.time)+model.opt.timestep)
                for n in ['lift_mid','lift_top']:data.ctrl[controls[n]]=reference.height/2
                # Servo gravity compensation is computed only for robot DOFs.
                data.qfrc_applied[:]=0;data.qfrc_applied[own_dofs]=data.qfrc_bias[own_dofs]
                previous_lift_velocity=float(data.qvel[lift_dofs].sum())
                mujoco.mj_step(model,data)
                measured_lift_velocity=float(data.qvel[lift_dofs].sum())
                lift_trace.append({'time':float(data.time),'phase':policy.phase,'goal_m':action.lift_height,'reference_height_m':reference.height,'reference_velocity_m_s':reference.velocity,'reference_acceleration_m_s2':reference.acceleration,'actual_height_m':float(sum(data.qpos[addresses[n]] for n in ['lift_mid','lift_top'])),'actual_velocity_m_s':measured_lift_velocity,'actual_acceleration_m_s2':(measured_lift_velocity-previous_lift_velocity)/model.opt.timestep,'solver_qacc_m_s2':float(data.qacc[lift_dofs].sum())})
                touches=set();forces=[]
                for ci in range(data.ncon):
                    co=data.contact[ci];g1,g2=int(co.geom1),int(co.geom2)
                    if fruit_geom not in (g1,g2):continue
                    other=g2 if g1==fruit_geom else g1
                    if other in finger_ids and co.dist<.003:
                        f=np.zeros(6);mujoco.mj_contactForce(model,data,ci,f)
                        if np.linalg.norm(f[:3])>.01:touches.add(other);forces.append(float(np.linalg.norm(f[:3])))
                if not latched and not detached and action.gripper_opening_pct<5 and len(touches)==2:
                    contact_time+=model.opt.timestep
                    if contact_time>.10:
                        R=data.xmat[roll].reshape(3,3);rel=R.T@(data.xpos[fruit_body]-data.xpos[roll])
                        rot=R.T@data.xmat[fruit_body].reshape(3,3);quat=Rotation.from_matrix(rot).as_quat()
                        model.eq_data[grasp,3:6]=rel;model.eq_data[grasp,6:10]=quat[[3,0,1,2]]
                        data.eq_active[grasp]=1;latched=True;latched_at=float(data.time);latch_tcp=data.site_xpos[tcp].copy();latch_jaw=float(data.qpos[addresses['gripper_moving']])
                        physics_events.append({'time':latched_at,'event':'two_finger_contact_latch','contact_forces_N':forces});print('PHYSICS contact latch',latched_at,forces,flush=True)
                elif not latched:contact_time=0
                if latched and not detached and data.time-latched_at>.25:
                    rows=(data.efc_id[:data.nefc]==stem)&(data.efc_type[:data.nefc]==int(mujoco.mjtConstraint.mjCNSTR_EQUALITY))
                    load=float(np.linalg.norm(data.efc_force[:data.nefc][rows][:3]))
                    if latch_tcp[1]-data.site_xpos[tcp,1]>.003 and load>2.0:
                        data.eq_active[stem]=0;detached=True;model.geom_rgba[model.geom('stem_visual').id,3]=0
                        physics_events.append({'time':float(data.time),'event':'stem_detached','constraint_load_N':load});print('PHYSICS stem detached',data.time,load,flush=True)
                if latched and detached and action.gripper_opening_pct>95:
                    data.eq_active[grasp]=0;latched=False
                    physics_events.append({'time':float(data.time),'event':'grasp_released'});print('PHYSICS released',data.time,flush=True)
            frames+=1
        # Independent physical evaluation, unavailable to policy while acting.
        ecfg=json.loads((HERE/'scene_evaluation_only.json').read_text());bc=np.array(ecfg['basket_center_rim']);p=data.xpos[fruit_body].copy()
        inside=bool(abs(p[0]-bc[0])<.15 and abs(p[1]-bc[1])<.13 and bc[2]-.20<p[2]<bc[2]-.04)
        summary={'phase':policy.phase,'controller_success':policy.phase=='SUCCESS','physical_success':inside and detached and not latched,'fruit_in_bin':inside,'detached':detached,'grasp_active':latched,
                 'frames':recorded_frames,'fps':fps,'video_duration_s':recorded_frames/fps,'simulation_time_s':float(data.time),'wall_time_s':time.monotonic()-wall,
                 'failure':policy.failure,'base_travel_m':float(data.qpos[addresses['base_y']]),'lift_final_m':float(data.qpos[addresses['lift_mid']]+data.qpos[addresses['lift_top']]),
                 'seed':cfg['seed'],'policy_inputs':['top_rgb','wrist_rgb','robot_joint_positions','robot_camera_calibration'],'forbidden_inputs_not_provided':['fruit_pose','fruit_id','depth','segmentation','attachment_flags'],
                 'simplifications':cfg['dynamics']+'; '+cfg['grasp'],'physics_events':physics_events}
        (out/'summary.json').write_text(json.dumps(summary,indent=2))
        (out/'controller_events.json').write_text(json.dumps(policy.events,indent=2))
        (out/'vision_trace.json').write_text(json.dumps(policy.trace,indent=2))
        (out/'robot_trace.json').write_text(json.dumps(robot_log,indent=2))
        (out/'evaluation_truth_only.json').write_text(json.dumps(truth,indent=2))
        (out/'lift_trace.json').write_text(json.dumps(lift_trace,indent=2))
        lift_check={'limits':lift_limits.to_dict(),'basis':'Total platform height/velocity = lift_mid + lift_top; each stage reference is half','reference_update_hz':1/model.opt.timestep,'motions':lift_motions,'peak_actual_velocity_m_s':max(abs(x['actual_velocity_m_s']) for x in lift_trace),'peak_reference_velocity_m_s':max(abs(x['reference_velocity_m_s']) for x in lift_trace),'peak_reference_acceleration_m_s2':max(abs(x['reference_acceleration_m_s2']) for x in lift_trace),'peak_actual_acceleration_during_lift_m_s2':max([abs(x['actual_acceleration_m_s2']) for x in lift_trace if x['phase']=='LIFT'] or [0.])}
        lift_check['speed_limit_pass']=lift_check['peak_actual_velocity_m_s']<=lift_limits.max_velocity_m_s+1e-6
        lift_check['reference_limits_pass']=lift_check['peak_reference_velocity_m_s']<=lift_limits.max_velocity_m_s+1e-9 and lift_check['peak_reference_acceleration_m_s2']<=lift_limits.max_acceleration_m_s2+1e-9
        lift_check['measured_acceleration_limit_pass_during_lift']=lift_check['peak_actual_acceleration_during_lift_m_s2']<=lift_limits.max_acceleration_m_s2+1e-4
        lift_check['acceleration_measurement']='Finite difference of actual platform qvel at each physics step; solver qacc logged separately'
        (out/'lift_validation.json').write_text(json.dumps(lift_check,indent=2))
        print(json.dumps(summary,indent=2),flush=True)
    finally:
        render.close()
        for v in videos.values():v.close()
        if combined:combined.close()

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--name',default='first_harvest');p.add_argument('--duration',type=float,default=110);p.add_argument('--fps',type=int,default=20);p.add_argument('--no-video',action='store_true');p.add_argument('--blackout',type=float,default=0)
    main(p.parse_args())
