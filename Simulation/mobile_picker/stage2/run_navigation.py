"""Interactive external-agent skills over a two-RGB navigation observation.

The simulator freezes only at idle decision boundaries to await an external
agent command. This validates skill decomposition, not live LLM latency.
"""
import argparse
import json
import math
from pathlib import Path
import sys
import time
sys.path.insert(0,str(Path(__file__).resolve().parent.parent))
import cv2
import mujoco
import numpy as np
from scipy.spatial.transform import Rotation
from run import Video,label
from navigation import NavObservation,TreePerception,NavigateToTree
from drivetrain import WheelVelocityPI

HERE=Path(__file__).resolve().parent

def main(args):
    cfg=json.loads((HERE/'config.json').read_text());out=HERE/'outputs'/args.name
    if out.exists() and any(out.iterdir()):
        raise FileExistsError(f'Output is not empty: {out}. Choose a fresh --name to preserve recordings and avoid replaying stale commands.')
    out.mkdir(parents=True,exist_ok=True)
    m=mujoco.MjModel.from_xml_path(str(HERE/'scene.xml'));d=mujoco.MjData(m)
    robot_q={n:int(m.jnt_qposadr[m.joint(n).id]) for n in cfg['arm_navigation_pose']}
    for n,value in cfg['arm_navigation_pose'].items():d.qpos[robot_q[n]]=value;d.ctrl[m.actuator(n).id]=value
    arm_dofs=[int(m.jnt_dofadr[m.joint(n).id]) for n in robot_q]
    wheels={n:m.actuator(n).id for n in ['wheel_l_f','wheel_l_b','wheel_r_f','wheel_r_b']}
    wheel_geoms={m.geom(n+'_contact').id:n for n in wheels}
    wheel_pi={n:WheelVelocityPI() for n in wheels}
    wheel_dofs={n:int(m.jnt_dofadr[m.joint(n).id]) for n in wheels}
    base=m.body('mobile_base').id;terrain=m.geom('terrain').id
    mujoco.mj_forward(m,d)
    perception=TreePerception(cfg);fps=20;substeps=10;frames=0;request_id=0;phase='SETTLE'
    skill=None;simple_until=None;simple_yaw=0.;idle=False;finished=False;done_at=None;nav_visits=[];events=[];private=[];vision=[]
    videos={n:Video(out/(n+'.mp4'),640,480,fps) for n in ['overview','top','wrist']}
    combined=Video(out/'synchronized.mp4',1280,960,fps)
    render=mujoco.Renderer(m,height=480,width=640)
    try:
        while d.time<180:
            t=float(d.time);q={n:float(d.qpos[a]) for n,a in robot_q.items()}
            images={}
            for name in ['top','wrist','overview']:
                render.update_scene(d,camera=name);images[name]=render.render().copy()
            visible=perception.observe(NavObservation(t,q,images['top'],images['wrist']))
            if frames%10==0:vision.append({'time':t,'visible':list(visible.values()),'phase':phase})
            if frames%100==0:
                progress={'time':t,'phase':phase,'visible_trees':list(visible.values()),'visited_tree_ids':[x['tree_id'] for x in nav_visits]}
                (out/'progress.json').write_text(json.dumps(progress,indent=2))
                for name in ['top','wrist']:cv2.imwrite(str(out/f'progress_{name}.png'),cv2.cvtColor(images[name],cv2.COLOR_RGB2BGR))
            v=w=0.
            if t>=.7 and phase=='SETTLE':idle=True
            if idle and not finished:
                for name in ['top','wrist']:cv2.imwrite(str(out/f'agent_{request_id}_{name}.png'),cv2.cvtColor(images[name],cv2.COLOR_RGB2BGR))
                request={'request_id':request_id,'simulation_time':t,'phase':'awaiting_agent','visited_tree_ids':[x['tree_id'] for x in nav_visits],'visible_trees':list(visible.values()),'images':{n:str(out/f'agent_{request_id}_{n}.png') for n in ['top','wrist']},'allowed_skills':['navigate_to_tree','inspect_tree','scan','finish','stop'],'observation_boundary':'Only two RGB images and robot-derived camera calibration; no simulator base/object poses, range/depth/IMU input'}
                (out/'request.json').write_text(json.dumps(request,indent=2));(out/f'request_{request_id}.json').write_text(json.dumps(request,indent=2))
                print('AGENT_REQUEST',json.dumps(request),flush=True)
                command_path=out/f'command_{request_id}.json'
                while not command_path.exists():time.sleep(.2)
                command=json.loads(command_path.read_text());name=command.get('skill')
                if name not in request['allowed_skills']:raise ValueError('Unknown agent skill')
                events.append({'time':t,'request_id':request_id,'command':command,'visible_tree_ids':sorted(visible)})
                print('AGENT_COMMAND',json.dumps(command),flush=True)
                request_id+=1;idle=False
                if name=='navigate_to_tree':
                    if command['tree_id'] not in visible:raise ValueError('Navigation requires a currently observed tree label')
                    skill=NavigateToTree(command['tree_id'],cfg,t);phase=f'NAVIGATE_TREE_{skill.id}'
                elif name in ['inspect_tree','scan']:
                    phase=name.upper();simple_until=t+min(float(command.get('duration_s',2.)),8.);simple_yaw=float(np.clip(command.get('yaw_speed',.25 if name=='scan' else 0.),-cfg['max_yaw_speed_rad_s'],cfg['max_yaw_speed_rad_s']))
                else:finished=True;phase='FINISHED' if name=='finish' else 'STOPPED';done_at=t
            if skill:
                v,w=skill.step(t,visible)
                if skill.done or skill.failed:
                    result={'time':t,'tree_id':skill.id,'status':'arrived' if skill.done else skill.failed}
                    events.append({'skill_result':result})
                    if skill.done:nav_visits.append(result)
                    print('SKILL_RESULT',json.dumps(result),flush=True)
                    skill=None;idle=True;phase='IDLE';v=w=0.
            elif simple_until is not None:
                w=simple_yaw
                if t>=simple_until:simple_until=None;idle=True;phase='IDLE';w=0.
            board=np.zeros((960,1280,3),np.uint8)
            board[:480,:640]=label(images['overview'],'CONTACT-DRIVEN 4WD / EVALUATION VIEW',t,phase,frames)
            board[:480,640:]=label(images['top'],'TOP RGB',t,phase,frames)
            board[480:,:640]=label(images['wrist'],'WRIST RGB',t,phase,frames)
            panel=board[480:,640:];panel[:]=[17,28,38]
            lines=['STAGE 2 / TWO-RGB TREE NAVIGATION','6-DOF base + four wheel-ground contacts','Uneven heightfield; dense fruit and foliage','',f'Skill: {phase}',f'Command v={v:.3f} m/s, yaw={w:.3f} rad/s',f'Visible tree labels: {sorted(visible)}',f'Visited trees: {[x["tree_id"] for x in nav_visits]}','', 'Marker-aided visual navigation prototype','No additional robot cameras / LiDAR / IMU','No simulator object/base pose into policy','IL picking policy: not implemented']
            for i,line in enumerate(lines):cv2.putText(panel,line,(16,30+32*i),cv2.FONT_HERSHEY_SIMPLEX,.48,(230,235,240),1,cv2.LINE_AA)
            combined.write(board)
            for name,video in videos.items():video.write(label(images[name],name.upper(),t,phase,frames))
            if idle or frames==20 or (finished and t-done_at>.5):cv2.imwrite(str(out/f'phase_{frames:05d}.png'),cv2.cvtColor(board,cv2.COLOR_RGB2BGR))
            # Private physical evaluation fields never enter the above observation.
            R=d.xmat[base].reshape(3,3);angles=Rotation.from_matrix(R).as_euler('xyz')
            contacts=set()
            for c in d.contact:
                if terrain in (c.geom1,c.geom2):
                    other=c.geom2 if c.geom1==terrain else c.geom1
                    if other in wheel_geoms:contacts.add(wheel_geoms[other])
            private.append({'time':t,'position':d.xpos[base].tolist(),'roll_pitch_yaw':angles.tolist(),'wheel_ground_contacts':sorted(contacts)})
            frames+=1
            if finished and t-done_at>1:break
            left=v-w*cfg['track_width_m']/2;right=v+w*cfg['track_width_m']/2
            wheel_targets={name:-(left if '_l_' in name else right)/cfg['wheel_radius_m'] for name in wheels}
            for _ in range(substeps):
                for name,id in wheels.items():d.ctrl[id]=wheel_pi[name].step(wheel_targets[name],float(d.qvel[wheel_dofs[name]]),m.opt.timestep)
                # No gravity compensation or position override on free base/wheels.
                d.qfrc_applied[:]=0;d.qfrc_applied[arm_dofs]=d.qfrc_bias[arm_dofs]
                mujoco.mj_step(m,d)
        summary={'finished':phase=='FINISHED','stopped':phase=='STOPPED','visited_tree_ids':[x['tree_id'] for x in nav_visits],'frames':frames,'fps':fps,'duration_s':frames/fps,'agent_backend':'External current-conversation agent via audited file skills; no deployed LLM service or latency claim','policy_inputs':['top_rgb','wrist_rgb','robot_joint_readings','known_camera_intrinsics/extrinsics','known_printed_marker_size'],'excluded_inputs':['simulator_base_pose','fruit_positions','tree_positions','depth','segmentation','IMU','range_sensor'],'IL_policy_implemented':False,'base_dynamics':cfg['dynamics_scope'],'navigation_limit':cfg['navigation_scope'],'peak_roll_deg':max(abs(x['roll_pitch_yaw'][0]) for x in private)*180/math.pi,'peak_pitch_deg':max(abs(x['roll_pitch_yaw'][1]) for x in private)*180/math.pi,'vertical_base_range_m':float(np.ptp([x['position'][2] for x in private if x['time']>.7]))}
        (out/'summary.json').write_text(json.dumps(summary,indent=2));(out/'agent_events.json').write_text(json.dumps(events,indent=2));(out/'perception_trace.json').write_text(json.dumps(vision,indent=2));(out/'evaluation_only.json').write_text(json.dumps(private,indent=2))
        print('SUMMARY',json.dumps(summary),flush=True)
    finally:
        render.close();combined.close()
        for video in videos.values():video.close()

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--name',default='rgb_tree_hop');main(p.parse_args())
