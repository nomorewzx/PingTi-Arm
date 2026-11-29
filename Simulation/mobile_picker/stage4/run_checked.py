"""Natural RGB navigation with verified robot-only self-collision paths."""
import argparse,json,math,sys,time
from pathlib import Path
HERE=Path(__file__).resolve().parent;PARENT=HERE.parent
sys.path.insert(0,str(PARENT));sys.path.insert(0,str(PARENT/'stage2'));sys.path.insert(0,str(PARENT/'stage3'))
import cv2,mujoco,numpy as np
from scipy.spatial.transform import Rotation
from run import Video,label
from drivetrain import WheelVelocityPI
from natural_vision import NaturalTreePerception,Observation
from natural_control import NavigateNaturalTree,WristFramer,JointSlew
from robot_safety import RobotSafety
from motion import SmoothTransition,stow_navigation_route

def save(p,v,compact=False):
    tmp=p.with_suffix('.tmp');tmp.write_text(json.dumps(v,indent=None if compact else 2,separators=(',',':') if compact else None));tmp.replace(p)

def main(args, model_dir=HERE):
    cfg=json.loads((model_dir/'config.json').read_text());out=model_dir/'outputs'/args.name
    if out.exists() and any(out.iterdir()):raise FileExistsError('Choose a fresh run name')
    out.mkdir(parents=True,exist_ok=True);guard=RobotSafety(model_dir)
    preflight=[]
    routes=[('release',stow_navigation_route(cfg)),('stow',stow_navigation_route(cfg,False)),('observe',[cfg['arm_navigation_pose'],cfg['arm_observation_seed']]),('restore',[cfg['arm_observation_seed'],cfg['arm_navigation_pose']])]
    for name,route in routes:
        for i,(a,b) in enumerate(zip(route,route[1:])):
            cert=guard.segment(a,b);preflight.append({'route':name,'segment':i,'start':a,'goal':b,**cert})
            if not cert['safe']:raise ValueError(('Unsafe preflight',name,i,cert))
    save(out/'preflight.json',preflight)
    m=mujoco.MjModel.from_xml_path(str(model_dir/'scene.xml'));d=mujoco.MjData(m)
    qadr={n:int(m.jnt_qposadr[m.joint(n).id]) for n in cfg['arm_stow_pose']};arm_dofs=[int(m.jnt_dofadr[m.joint(n).id]) for n in qadr]
    for n,v in cfg['arm_stow_pose'].items():d.qpos[qadr[n]]=v;d.ctrl[m.actuator(n).id]=v
    slew=JointSlew(cfg['arm_stow_pose'],cfg);refs=dict(cfg['arm_stow_pose'])
    wheels={n:m.actuator(n).id for n in ['wheel_l_f','wheel_l_b','wheel_r_f','wheel_r_b']};wheel_dofs={n:int(m.jnt_dofadr[m.joint(n).id]) for n in wheels};wheel_q={n:int(m.jnt_qposadr[m.joint(n).id]) for n in wheels};pi={n:WheelVelocityPI() for n in wheels}
    wheel_geoms={m.geom(n+'_contact').id:n for n in wheels};base=m.body('mobile_base').id;terrain=m.geom('terrain').id
    mujoco.mj_forward(m,d);perception=NaturalTreePerception(cfg);render=mujoco.Renderer(m,height=480,width=640)
    fps=20;frames=0;phase='STOW_SETTLE';idle=False;finished=False;done_at=None;request_id=0;nav=None;framer=None;transition=None;transition_next=None;transition_hold=None;pending_restore=False;scan_until=None;scan_yaw=0.;inspection_pending=None;visible={};visits=[];inspections=[];events=[];private=[];vision=[];joint_trace=[];safety_trace=[];motion_plans=[];rejected=[];fault=None;minimum=.15;ref_min=.15
    safety_names=list(qadr)+list(wheels);previous_actual=None;previous_reference=dict(refs)
    transition_queue=[];route_final=None
    videos={n:Video(out/(n+'.mp4'),640,480,fps) for n in ['overview','top','wrist']};combined=Video(out/'synchronized.mp4',1280,960,fps)
    def begin_transition(goal,next_action,name):
        nonlocal transition,transition_next,transition_hold,phase,slew
        actual=dict(refs);cert=guard.segment(actual,goal)
        motion_plans.append({'time':float(d.time),'phase':name,'start':actual,'goal':goal,'certificate':cert})
        if not cert['safe']:raise RuntimeError(('Unsafe transition rejected',name,cert))
        transition=SmoothTransition(actual,goal,float(d.time),cfg);transition_next=next_action;transition_hold=None;phase=name;slew=JointSlew(actual,cfg)
    def begin_route(release):
        nonlocal transition_queue,route_final
        route=stow_navigation_route(cfg,release);prefix='REST_RELEASE' if release else 'RETURN_TO_REST'
        transition_queue=[(goal,f'{prefix}_{i+1}') for i,goal in enumerate(route[1:])];route_final='idle' if release else 'finish'
        goal,name=transition_queue.pop(0);begin_transition(goal,'route',name)
    try:
        while d.time<300:
            t=float(d.time);q={n:float(d.qpos[a]) for n,a in qadr.items()};images={}
            for name in ['top','wrist','overview']:
                render.update_scene(d,camera=name);images[name]=render.render().copy()
            if frames%2==0:
                visible=perception.observe(Observation(t,q,images['top'],images['wrist']));vision.append({'time':t,'phase':phase,'visible':list(visible.values()),'diagnostics':perception.last_diagnostics})
            if frames%100==0:
                save(out/'progress.json',{'time':t,'phase':phase,'visible':list(visible.values()),'visited_tracks':[v['track_id'] for v in visits],'inspected_tracks':[v['track_id'] for v in inspections if v['status']=='framed'],'minimum_self_clearance_m':minimum,'framing':framer.latest if framer else None})
                for n in ['top','wrist']:cv2.imwrite(str(out/f'progress_{n}.png'),cv2.cvtColor(images[n],cv2.COLOR_RGB2BGR))
            v=w=0.
            if phase=='STOW_SETTLE' and t>=1.:begin_route(True)
            if transition is not None and transition.complete(t):
                error=max(abs(q[n]-transition.goal[n]) for n in qadr)
                if error<.015 and max(abs(float(d.qvel[j])) for j in arm_dofs)<.005:
                    if transition_hold is None:transition_hold=t
                    if t-transition_hold>.60:
                        action=transition_next;transition=None;transition_hold=None;slew=JointSlew(refs,cfg)
                        if action=='route':
                            if transition_queue:
                                goal,name=transition_queue.pop(0);begin_transition(goal,'route',name);action=None
                            else:action=route_final
                        if action=='idle':idle=True;phase='IDLE_NAVIGATION'
                        elif action=='frame':
                            framer=WristFramer(cfg,inspection_pending['xy'],t);framer.track_id=inspection_pending['track_id'];phase=f'FRAME_CANOPY_{framer.track_id}'
                        elif action=='finish':finished=True;phase='FINISHED';done_at=t
            if idle and not finished:
                for n in ['top','wrist']:cv2.imwrite(str(out/f'agent_{request_id}_{n}.png'),cv2.cvtColor(images[n],cv2.COLOR_RGB2BGR))
                req={'request_id':request_id,'simulation_time':t,'robot_mode':'NAVIGATION','visible_tracks':list(visible.values()),'visited_tracks':[x['track_id'] for x in visits],'inspected_tracks':[x['track_id'] for x in inspections if x['status']=='framed'],'images':{n:str(out/f'agent_{request_id}_{n}.png') for n in ['top','wrist']},'allowed_skills':['navigate_to_tree','inspect_canopy','scan','finish','stop'],'self_collision_guard':'Robot CAD only, 8 mm clearance, every physics step + adaptive joint-path checks; no environment truth','boundary':'Only two RGB environment views + existing robot joint feedback/calibration; no orchard coordinates/depth/labels'}
                save(out/'request.json',req);save(out/f'request_{request_id}.json',req);print('AGENT_REQUEST',json.dumps(req),flush=True)
                path=out/f'command_{request_id}.json'
                while not path.exists():time.sleep(.2)
                command=json.loads(path.read_text());name=command.get('skill')
                if name not in req['allowed_skills']:raise ValueError('Unknown skill')
                events.append({'time':t,'request_id':request_id,'command':command,'visible_track_ids':sorted(visible)});print('AGENT_COMMAND',json.dumps(command),flush=True);request_id+=1;idle=False
                if name=='navigate_to_tree':
                    ident=int(command['track_id'])
                    if ident not in visible:raise ValueError('Target must be currently observed')
                    nav=NavigateNaturalTree(ident,cfg,t);phase=f'NAVIGATE_TRACK_{ident}'
                elif name=='inspect_canopy':
                    ident=int(command['track_id'])
                    if ident not in visible:raise ValueError('Inspection must start from an observed stem')
                    xy=visible[ident]['relative_position_m'];measure=WristFramer(cfg,xy,t).measure(images['wrist'],q)
                    inspection_pending={'track_id':ident,'xy':xy,'initial':measure,'command_time':t}
                    cv2.imwrite(str(out/f'canopy_{ident}_before.png'),cv2.cvtColor(images['wrist'],cv2.COLOR_RGB2BGR));begin_transition(cfg['arm_observation_seed'],'frame',f'NAV_TO_OBSERVATION_{ident}')
                elif name=='scan':scan_until=t+min(8.,max(.1,float(command.get('duration_s',2.))));scan_yaw=float(np.clip(command.get('yaw_speed',.3),-.35,.35));phase='SCAN'
                elif name=='finish':begin_route(False)
                else:finished=True;phase='STOPPED';done_at=t
            if nav is not None:
                v,w=nav.step(t,visible)
                if nav.done or nav.failed:
                    result={'time':t,'track_id':nav.id,'status':'arrived' if nav.done else nav.failed};events.append({'skill_result':result});print('SKILL_RESULT',json.dumps(result),flush=True)
                    if nav.done:visits.append(result)
                    nav=None;idle=True;phase='IDLE_NAVIGATION';v=w=0.
            elif framer is not None:
                goals=framer.step(t,images['wrist'],q)
                if goals:
                    view=framer.latest
                    framed_now=view is not None and view['margin_fraction']>.065 and max(abs(e) for e in view['center_error'])<.085 and view['red_pixels']>150
                    if framed_now:
                        # A valid view is held; do not chase zero pixel error
                        # into a joint limit or a robot-geometry exclusion zone.
                        slew.set_goal(dict(refs))
                    else:
                        accepted=False
                        for scale in [1.,.5,.25,.125,.0625,.03125]:
                            target={**refs,**{n:refs[n]+scale*(g-refs[n]) for n,g in goals.items()}}
                            cert=guard.segment(refs,target)
                            if cert['safe']:
                                slew.set_goal(target);accepted=True;break
                            rejected.append({'time':t,'goal':target,'violation':cert['violation'],'executed':False})
                        if not accepted:
                            slew.set_goal(dict(refs))
                            # Keep the guard strict. Let the bounded visual
                            # skill return a timeout if no feasible view exists.

                if framer.done or framer.failed:
                    result={'time':t,'track_id':framer.track_id,'status':'framed' if framer.done and not framer.failed else framer.failed,'initial':inspection_pending['initial'],'initial_at_observation_seed':framer.initial,'final':framer.latest}
                    inspections.append(result);events.append({'skill_result':result});print('SKILL_RESULT',json.dumps(result),flush=True);cv2.imwrite(str(out/f'canopy_{framer.track_id}_after.png'),cv2.cvtColor(images['wrist'],cv2.COLOR_RGB2BGR));framer=None;pending_restore=True;phase='OBSERVATION_SETTLE'
            elif pending_restore:
                if max(abs(x) for x in slew.v.values())<.0005 and max(abs(float(d.qvel[j])) for j in arm_dofs)<.005:
                    pending_restore=False;begin_transition(cfg['arm_navigation_pose'],'idle','OBSERVATION_TO_NAVIGATION')
            elif scan_until is not None:
                w=scan_yaw
                if t>=scan_until:scan_until=None;idle=True;phase='IDLE_NAVIGATION';w=0.
            board=np.zeros((960,1280,3),np.uint8);board[:480,:640]=label(images['overview'],'ORCHARD OVERVIEW / RECORDING ONLY',t,phase,frames);board[:480,640:]=label(images['top'],'TOP RGB',t,phase,frames);board[480:,:640]=label(images['wrist'],'WRIST RGB / CHECKED ACTIVE VIEW',t,phase,frames)
            panel=board[480:,640:];panel[:]=[17,28,38]
            lines=['COLLISION-CHECKED POSES',f'Camera mast offset: {cfg.get("mast_offset_mm",0)} mm','Stow - navigation - active observation','',f'Phase: {phase}',f'Command v={v:.3f} m/s, yaw={w:.3f} rad/s',f'Self clearance min: {minimum*1000:.2f} mm',f'Visited natural tracks: {[x["track_id"] for x in visits]}',f'Framed: {[x["track_id"] for x in inspections if x["status"]=="framed"]}','','Two RGB views; no orchard truth into policy','200 Hz actual/reference geometry checks','IL picking: not connected']
            for i,line in enumerate(lines):cv2.putText(panel,line,(14,29+31*i),cv2.FONT_HERSHEY_SIMPLEX,.46,(230,235,240),1,cv2.LINE_AA)
            combined.write(board)
            for n,video in videos.items():video.write(label(images[n],n.upper(),t,phase,frames))
            if idle or frames<2 or (finished and t-done_at>.5):cv2.imwrite(str(out/f'phase_{frames:05d}.png'),cv2.cvtColor(board,cv2.COLOR_RGB2BGR))
            contacts=set();wood=set();self_contacts=[]
            for c in d.contact:
                names=[m.geom(id).name or '' for id in [c.geom1,c.geom2]]
                if all(n.startswith('self_part_') for n in names):self_contacts.append(names)
                if terrain in [c.geom1,c.geom2]:
                    other=c.geom2 if c.geom1==terrain else c.geom1
                    if other in wheel_geoms:contacts.add(wheel_geoms[other])
                for n in names:
                    if '_trunk' in n or '_branch_' in n:wood.add(n)
            angles=Rotation.from_matrix(d.xmat[base].reshape(3,3)).as_euler('xyz');private.append({'time':t,'position':d.xpos[base].tolist(),'roll_pitch_yaw':angles.tolist(),'wheel_ground_contacts':sorted(contacts),'wood_contacts':sorted(wood),'self_contacts':self_contacts})
            joint_trace.append({'time':t,'joints':q,'joint_velocity':{n:float(d.qvel[m.jnt_dofadr[m.joint(n).id]]) for n in qadr}});frames+=1
            if finished and t-done_at>1:break
            left=v-w*cfg['track_width_m']/2;right=v+w*cfg['track_width_m']/2;targets={n:-(left if '_l_' in n else right)/cfg['wheel_radius_m'] for n in wheels}
            for _ in range(10):
                if transition is not None:next_refs=transition.sample(float(d.time))
                else:next_refs=slew.step(m.opt.timestep)
                if any(abs(next_refs[n]-previous_reference[n])>1e-12 for n in refs):
                    cert=guard.segment(previous_reference,next_refs)
                    if not cert['safe']:fault={'time':float(d.time),'stage':'reference_path','certificate':cert};break
                refs=next_refs;previous_reference=dict(refs)
                for n,value in refs.items():d.ctrl[m.actuator(n).id]=value
                for n,id in wheels.items():d.ctrl[id]=pi[n].step(targets[n],float(d.qvel[wheel_dofs[n]]),m.opt.timestep)
                d.qfrc_applied[:]=0;d.qfrc_applied[arm_dofs]=d.qfrc_bias[arm_dofs];mujoco.mj_step(m,d)
                actual={n:float(d.qpos[a]) for n,a in qadr.items()};actual.update({n:float(d.qpos[a]) for n,a in wheel_q.items()});check=guard.state(actual);minimum=min(minimum,check['minimum_clearance_m'])
                cert=guard.segment(previous_actual,actual) if previous_actual is not None else {'safe':check['clearance_satisfied'],'checked_states':1}
                safety_trace.append({'time':float(d.time),'q':[actual[n] for n in safety_names],'reference':[refs[n] for n in qadr],'minimum_clearance_m':check['minimum_clearance_m'],'pair_geoms':check['pair_geoms'],'actual_interval_certified':cert['safe'],'interval_checked_states':cert['checked_states']})
                previous_actual=actual
                if not check['clearance_satisfied'] or not cert['safe']:fault={'time':float(d.time),'stage':'actual_path','check':check,'certificate':cert};break
            if fault:phase='SAFETY_STOP';print('SAFETY_STOP',json.dumps(fault),flush=True);break
        summary={'finished':phase=='FINISHED','stopped':phase=='STOPPED','safety_fault':fault,'visited_tracks':[x['track_id'] for x in visits],'inspections':inspections,'frames':frames,'fps':fps,'duration_s':frames/fps,'minimum_self_clearance_m':minimum,'required_self_clearance_m':guard.margin,'checked_actual_physics_states':len(safety_trace),'all_actual_intervals_certified':all(x['actual_interval_certified'] for x in safety_trace),'self_contact_frames':sum(bool(x['self_contacts']) for x in private),'wood_contact_frames':sum(bool(x['wood_contacts']) for x in private),'rejected_image_framing_goals':len(rejected),'camera_mast_moved':bool(cfg.get('mast_offset_mm',0)),'policy_environment_inputs':['top_rgb','wrist_rgb'],'IL_policy_implemented':False,'agent_backend':'Current-conversation LLM bounded skills; pauses at idle decisions, not a deployed service','peak_roll_deg':max(abs(x['roll_pitch_yaw'][0]) for x in private)*180/math.pi,'peak_pitch_deg':max(abs(x['roll_pitch_yaw'][1]) for x in private)*180/math.pi,'vertical_base_range_m':float(np.ptp([x['position'][2] for x in private if x['time']>1.]))}
        for n,value in [('summary',summary),('agent_events',events),('perception_trace',vision),('evaluation_only',private),('joint_trace',joint_trace),('motion_plans',motion_plans),('rejected_goals',rejected),('safety_trace',{'joint_names':safety_names,'reference_joint_names':list(qadr),'samples':safety_trace})]:save(out/(n+'.json'),value,compact=n=='safety_trace')
        print('SUMMARY',json.dumps(summary),flush=True)
    finally:
        render.close();combined.close()
        for v in videos.values():v.close()

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--name',default='checked_orchard_v1');main(p.parse_args())
