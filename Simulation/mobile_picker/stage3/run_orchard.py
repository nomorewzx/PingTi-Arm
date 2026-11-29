"""Two-RGB marker-free orchard episode, external task agent, no IL branch."""
import argparse,json,math,sys,time
from pathlib import Path
HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent))
sys.path.insert(0,str(HERE.parent/'stage2'))
import cv2,mujoco,numpy as np
from scipy.spatial.transform import Rotation
from run import Video,label
from drivetrain import WheelVelocityPI
from natural_vision import NaturalTreePerception,Observation
from natural_control import NavigateNaturalTree,WristFramer,JointSlew

def save_json(p,v):
    temporary=p.with_suffix('.tmp');temporary.write_text(json.dumps(v,indent=2));temporary.replace(p)

def main(args):
    cfg=json.loads((HERE/'config.json').read_text());out=HERE/'outputs'/args.name
    if out.exists() and any(out.iterdir()):raise FileExistsError('Choose a fresh output name')
    out.mkdir(parents=True,exist_ok=True)
    m=mujoco.MjModel.from_xml_path(str(HERE/'scene.xml'));d=mujoco.MjData(m)
    qadr={n:int(m.jnt_qposadr[m.joint(n).id]) for n in cfg['arm_navigation_pose']}
    arm_dofs=[int(m.jnt_dofadr[m.joint(n).id]) for n in qadr]
    for n,v in cfg['arm_navigation_pose'].items():d.qpos[qadr[n]]=v;d.ctrl[m.actuator(n).id]=v
    slew=JointSlew(cfg['arm_navigation_pose'],cfg)
    wheels={n:m.actuator(n).id for n in ['wheel_l_f','wheel_l_b','wheel_r_f','wheel_r_b']}
    wheel_dofs={n:int(m.jnt_dofadr[m.joint(n).id]) for n in wheels};pi={n:WheelVelocityPI() for n in wheels}
    wheel_geoms={m.geom(n+'_contact').id:n for n in wheels};base=m.body('mobile_base').id;terrain=m.geom('terrain').id
    mujoco.mj_forward(m,d);perception=NaturalTreePerception(cfg);render=mujoco.Renderer(m,height=480,width=640)
    fps=20;frames=0;phase='SETTLE';idle=False;finished=False;done_at=None;request_id=0;skill=None;framer=None;restore_until=None;scan_until=None;scan_yaw=0.;visible={};nav_visits=[];inspections=[];events=[];private=[];trace=[];joint_trace=[]
    videos={n:Video(out/(n+'.mp4'),640,480,fps) for n in ['overview','top','wrist']};combined=Video(out/'synchronized.mp4',1280,960,fps)
    try:
        while d.time<260:
            t=float(d.time);q={n:float(d.qpos[a]) for n,a in qadr.items()};images={}
            for name in ['top','wrist','overview']:
                render.update_scene(d,camera=name);images[name]=render.render().copy()
            # Natural detection at 10 Hz; motor servo and physics remain 200 Hz.
            if frames%2==0:
                visible=perception.observe(Observation(t,q,images['top'],images['wrist']))
                trace.append({'time':t,'phase':phase,'visible':list(visible.values()),'diagnostics':perception.last_diagnostics})
            if frames%100==0:
                save_json(out/'progress.json',{'time':t,'phase':phase,'visible':list(visible.values()),'visited_tracks':[x['track_id'] for x in nav_visits],'framing':framer.latest if framer else None})
                for n in ['top','wrist']:cv2.imwrite(str(out/f'progress_{n}.png'),cv2.cvtColor(images[n],cv2.COLOR_RGB2BGR))
            v=w=0.
            if phase=='SETTLE' and t>=1.:idle=True
            if idle and not finished:
                for n in ['top','wrist']:cv2.imwrite(str(out/f'agent_{request_id}_{n}.png'),cv2.cvtColor(images[n],cv2.COLOR_RGB2BGR))
                req={'request_id':request_id,'simulation_time':t,'visible_tracks':list(visible.values()),'visited_tracks':[x['track_id'] for x in nav_visits],'inspected_tracks':[x['track_id'] for x in inspections if x['status']=='framed'],'images':{n:str(out/f'agent_{request_id}_{n}.png') for n in ['top','wrist']},'allowed_skills':['navigate_to_tree','inspect_canopy','scan','finish','stop'],'boundary':'Two RGB only for environment perception; robot joints for FK/motor control; no world map, labels, simulator depth or poses'}
                save_json(out/'request.json',req);save_json(out/f'request_{request_id}.json',req);print('AGENT_REQUEST',json.dumps(req),flush=True)
                path=out/f'command_{request_id}.json'
                while not path.exists():time.sleep(.2)
                command=json.loads(path.read_text());name=command.get('skill')
                if name not in req['allowed_skills']:raise ValueError('Unknown skill')
                events.append({'time':t,'request_id':request_id,'command':command,'visible_track_ids':sorted(visible)})
                print('AGENT_COMMAND',json.dumps(command),flush=True);request_id+=1;idle=False
                if name=='navigate_to_tree':
                    ident=int(command['track_id'])
                    if ident not in visible:raise ValueError('Need a currently observed natural track')
                    slew.set_goal(cfg['arm_navigation_pose']);skill=NavigateNaturalTree(ident,cfg,t);phase=f'NAVIGATE_TRACK_{ident}'
                elif name=='inspect_canopy':
                    ident=int(command['track_id'])
                    if ident not in visible:raise ValueError('Need an observed stem to anchor the inspection')
                    framer=WristFramer(cfg,visible[ident]['relative_position_m'],t);framer.track_id=ident;phase=f'FRAME_CANOPY_{ident}'
                    cv2.imwrite(str(out/f'canopy_{ident}_before.png'),cv2.cvtColor(images['wrist'],cv2.COLOR_RGB2BGR))
                elif name=='scan':scan_until=t+min(8.,max(.1,float(command.get('duration_s',2.))));scan_yaw=float(np.clip(command.get('yaw_speed',.30),-.35,.35));phase='SCAN'
                else:finished=True;phase='FINISHED' if name=='finish' else 'STOPPED';done_at=t
            if skill:
                v,w=skill.step(t,visible)
                if skill.done or skill.failed:
                    result={'time':t,'track_id':skill.id,'status':'arrived' if skill.done else skill.failed};events.append({'skill_result':result});print('SKILL_RESULT',json.dumps(result),flush=True)
                    if skill.done:nav_visits.append(result)
                    skill=None;idle=True;phase='IDLE';v=w=0.
            elif framer:
                goals=framer.step(t,images['wrist'],q);slew.set_goal(goals)
                if framer.done or framer.failed:
                    result={'time':t,'track_id':framer.track_id,'status':'framed' if framer.done else framer.failed,'initial':framer.initial,'final':framer.latest};inspections.append(result);events.append({'skill_result':result});print('SKILL_RESULT',json.dumps(result),flush=True)
                    cv2.imwrite(str(out/f'canopy_{framer.track_id}_after.png'),cv2.cvtColor(images['wrist'],cv2.COLOR_RGB2BGR))
                    framer=None;phase='RESTORE_NAV_VIEW';slew.set_goal(cfg['arm_navigation_pose']);restore_until=t+5.
            elif restore_until is not None:
                if t>=restore_until and max(abs(q[n]-cfg['arm_navigation_pose'][n]) for n in ['base_yaw','wrist_pitch'])<.025:restore_until=None;idle=True;phase='IDLE'
            elif scan_until is not None:
                w=scan_yaw
                if t>=scan_until:scan_until=None;idle=True;phase='IDLE';w=0.
            board=np.zeros((960,1280,3),np.uint8)
            board[:480,:640]=label(images['overview'],'ORCHARD OVERVIEW / RECORDING ONLY',t,phase,frames)
            board[:480,640:]=label(images['top'],'TOP RGB',t,phase,frames);board[480:,:640]=label(images['wrist'],'WRIST RGB / ACTIVE VIEW',t,phase,frames)
            panel=board[480:,640:];panel[:]=[17,28,38]
            lines=['STAGE 3 / MARKER-FREE ROW ORCHARD','3 rows x 4 columns; natural trunk features','RGB two-view triangulation / visual servo','',f'Skill: {phase}',f'Command v={v:.3f} m/s, yaw={w:.3f} rad/s',f'Visible natural tracks: {sorted(visible)}',f'Visited: {[x["track_id"] for x in nav_visits]}',f'Framed: {[x["track_id"] for x in inspections if x["status"]=="framed"]}','','No signs / extra cameras / LiDAR / IMU','No simulator map, object pose or depth','IL picking: not implemented']
            for i,line in enumerate(lines):cv2.putText(panel,line,(14,29+31*i),cv2.FONT_HERSHEY_SIMPLEX,.46,(230,235,240),1,cv2.LINE_AA)
            combined.write(board)
            for n,video in videos.items():video.write(label(images[n],n.upper(),t,phase,frames))
            if idle or (finished and t-done_at>.5):cv2.imwrite(str(out/f'phase_{frames:05d}.png'),cv2.cvtColor(board,cv2.COLOR_RGB2BGR))
            # Private evaluator after control: never passed to perception/skills.
            angles=Rotation.from_matrix(d.xmat[base].reshape(3,3)).as_euler('xyz');contacts=set();obstacles=set()
            for c in d.contact:
                if terrain in (c.geom1,c.geom2):
                    other=c.geom2 if c.geom1==terrain else c.geom1
                    if other in wheel_geoms:contacts.add(wheel_geoms[other])
                else:
                    for id in [c.geom1,c.geom2]:
                        n=m.geom(id).name or ''
                        if '_trunk' in n or '_branch_' in n:obstacles.add(n)
            private.append({'time':t,'position':d.xpos[base].tolist(),'roll_pitch_yaw':angles.tolist(),'wheel_ground_contacts':sorted(contacts),'wood_contacts':sorted(obstacles)})
            joint_trace.append({'time':t,'joints':q,'joint_velocity':{n:float(d.qvel[m.jnt_dofadr[m.joint(n).id]]) for n in qadr}})
            frames+=1
            if finished and t-done_at>1:break
            left=v-w*cfg['track_width_m']/2;right=v+w*cfg['track_width_m']/2
            targets={n:-(left if '_l_' in n else right)/cfg['wheel_radius_m'] for n in wheels}
            for _ in range(10):
                refs=slew.step(m.opt.timestep)
                for n,value in refs.items():d.ctrl[m.actuator(n).id]=value
                for n,id in wheels.items():d.ctrl[id]=pi[n].step(targets[n],float(d.qvel[wheel_dofs[n]]),m.opt.timestep)
                d.qfrc_applied[:]=0;d.qfrc_applied[arm_dofs]=d.qfrc_bias[arm_dofs];mujoco.mj_step(m,d)
        summary={'finished':phase=='FINISHED','stopped':phase=='STOPPED','visited_tracks':[x['track_id'] for x in nav_visits],'inspections':inspections,'frames':frames,'fps':fps,'duration_s':frames/fps,'policy_environment_inputs':['top_rgb','wrist_rgb'],'additional_robot_feedback':'Joint readings for camera FK and wheel/arm servo','forbidden_environment_inputs':['tree/fruit/base world poses','scene graph ground truth','renderer depth/segmentation','tree signs','IMU','range sensors'],'IL_policy_implemented':False,'agent_backend':'Current-conversation LLM via bounded file skills; idle decision pauses, no deployed LLM latency test','navigation_scope':cfg['navigation_scope'],'peak_roll_deg':max(abs(x['roll_pitch_yaw'][0]) for x in private)*180/math.pi,'peak_pitch_deg':max(abs(x['roll_pitch_yaw'][1]) for x in private)*180/math.pi,'vertical_base_range_m':float(np.ptp([x['position'][2] for x in private if x['time']>1.])),'wood_contact_frames':sum(bool(x['wood_contacts']) for x in private)}
        for n,value in [('summary',summary),('agent_events',events),('perception_trace',trace),('evaluation_only',private),('joint_trace',joint_trace)]:save_json(out/(n+'.json'),value)
        print('SUMMARY',json.dumps(summary),flush=True)
    finally:
        render.close();combined.close()
        for video in videos.values():video.close()

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--name',default='natural_orchard_v1');main(p.parse_args())
