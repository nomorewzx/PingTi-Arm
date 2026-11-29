"""Vision-driven harvesting policy.

The only input is Observation: two RGB images, calibrated camera poses derived
from encoders, and robot joint positions. No full-scene MuJoCo model/data, depth,
segmentation IDs, fruit coordinates, attachment flags or evaluation data enter it.
"""
from dataclasses import dataclass
import numpy as np
from vision import CameraFrame,detect,triangulate,sphere_estimate,plane_estimate
from robot_kinematics import Kinematics,ARM
from gripper import OpeningTrajectory
from lift import LiftLimits,LiftTrajectory

@dataclass(frozen=True)
class Observation:
    time: float
    joints: dict
    top: CameraFrame
    wrist: CameraFrame

@dataclass
class Action:
    forward_speed: float
    yaw_speed: float
    lift_height: float
    arm: dict
    gripper_opening_pct: float

class HarvestController:
    def __init__(self,radius=.022,bin_height=.60,lift_limits=None):
        self.kin=Kinematics();self.radius=radius;self.bin_height=bin_height
        self.phase='ACQUIRE';self.since=0.;self.target=None;self.bin=None
        self.arm_goal={n:0. for n in ARM};self.arm_goal['shoulder_pitch']=.22;self.arm_goal['wrist_pitch']=-.22
        self.lift_goal=0.;self.grip=100.
        self.lift_limits=lift_limits or LiftLimits();self.lift_expected_duration=0.
        self.last_lift_time=None;self.last_lift_height=0.;self.lift_velocity_estimate=0.
        self.gripper_trajectory=OpeningTrajectory(initial=100.,duration=1.5)
        self.ik_time=-10.;self.events=[];self.trace=[];self.release_at=None
        self.last_red=None;self.bin_seen_frames=0;self.failure=None
        self.have_stereo=False
        self.acquire_samples=[];self.first_seen=None;self.map_anchor=None
    def change(self,phase,time,**extra):
        self.events.append({'time':round(time,3),'phase':phase,**extra});self.phase=phase;self.since=time
        print(f'{time:6.2f}s {phase} {extra}',flush=True)
    def move_tool(self,point,direction,obs):
        if obs.time-self.ik_time>=.20:
            self.arm_goal,self.ik_error=self.kin.ik(point,direction,obs.joints);self.ik_time=obs.time
        return np.linalg.norm(self.kin.tcp()-point)
    def step(self,obs):
        t=obs.time;dt=t-self.since;self.kin.set_state(obs.joints)
        height=obs.joints['lift_mid']+obs.joints['lift_top']
        elapsed=t-self.last_lift_time if self.last_lift_time is not None else 0.
        self.lift_velocity_estimate=(height-self.last_lift_height)/elapsed if elapsed>1e-8 else 0.
        self.last_lift_time=t;self.last_lift_height=height
        top_d=detect(obs.top);wrist_d=detect(obs.wrist)
        estimate=triangulate([obs.top,obs.wrist],[top_d,wrist_d])
        method='two_rgb_rays'
        if estimate is None:
            candidates=[(f,d) for f,d in [(obs.top,top_d),(obs.wrist,wrist_d)] if d is not None]
            if candidates:
                f,d=max(candidates,key=lambda p:p[1].area);estimate=sphere_estimate(f,d,self.radius);method='rgb_sphere_size_prior'
        if estimate is not None and np.all(np.isfinite(estimate)):
            self.last_red=estimate
            reliable=method=='two_rgb_rays'
            if self.phase=='ACQUIRE':
                if self.first_seen is None:self.first_seen=t
                if reliable or not self.have_stereo:
                    if reliable and not self.have_stereo:self.acquire_samples=[]
                    self.acquire_samples.append(estimate.copy())
                    self.target=np.median(self.acquire_samples[-25:],axis=0)
                    if reliable:self.have_stereo=True
            elif self.phase in ['APPROACH','LIFT'] and reliable and self.map_anchor is not None:
                # Static-landmark innovation gate: partial occlusion can move a
                # red contour centroid without the fruit physically moving.
                if np.linalg.norm(estimate-self.map_anchor)<.008:
                    self.target=.95*self.target+.05*estimate
        bd=detect(obs.top,'bin')
        if bd is not None:
            e=plane_estimate(obs.top,bd,self.bin_height)
            if e is not None:self.bin=e if self.bin is None else .8*self.bin+.2*e
        if round(t*20)%5==0:self.trace.append({'time':round(t,3),'phase':self.phase,'top_uv':top_d.uv.tolist() if top_d else None,'wrist_uv':wrist_d.uv.tolist() if wrist_d else None,'estimate':estimate.tolist() if estimate is not None else None,'method':method,'target':self.target.tolist() if self.target is not None else None,'bin_estimate':self.bin.tolist() if self.bin is not None else None})
        v=w=0.;tcp=self.kin.tcp()
        if self.phase=='ACQUIRE':
            if self.target is not None and len(self.acquire_samples)>=15 and t-self.first_seen>.75:
                self.map_anchor=self.target.copy();self.change('APPROACH',t,visual_target=self.target.tolist(),samples=len(self.acquire_samples))
        elif self.phase=='APPROACH':
            if self.target is not None:
                delta=self.target[:2]-np.array([obs.joints['base_x'],obs.joints['base_y']])
                heading=obs.joints['base_heading'];desired=np.arctan2(-delta[0],delta[1]);err=np.arctan2(np.sin(desired-heading),np.cos(desired-heading))
                w=np.clip(2*err,-.25,.25);distance=np.linalg.norm(delta)
                v=np.clip(.55*(distance-.62),0,.12)*max(0,np.cos(err))
                if distance<.635:
                    self.lift_goal=float(np.clip(self.target[2]-.74,.10,.26))
                    self.lift_expected_duration=LiftTrajectory(height,self.lift_goal,t,self.lift_limits).duration
                    self.change('LIFT',t,height=self.lift_goal,expected_motion_s=self.lift_expected_duration)
        elif self.phase=='LIFT':
            if abs(height-self.lift_goal)<.002 and abs(self.lift_velocity_estimate)<.001 and dt>=self.lift_expected_duration+.10:
                self.change('PREGRASP',t)
        elif self.phase=='PREGRASP':
            point=self.target-np.array([0,.085,0]);err=self.move_tool(point,[0,1,0],obs)
            if err<.010 and dt>1:self.change('INSERT',t)
        elif self.phase=='INSERT':
            point=self.target.copy();err=self.move_tool(point,[0,1,0],obs)
            if err<.009 and dt>1:
                self.pick_reference=self.target.copy();self.change('CLOSE',t)
        elif self.phase=='CLOSE':
            self.grip=0.
            if dt>self.gripper_trajectory.duration+.45:self.change('PULL',t)
        elif self.phase=='PULL':
            point=self.pick_reference-np.array([0,.085,0]);err=self.move_tool(point,[0,1,0],obs)
            if dt>3 and err<.015:
                if self.last_red is not None and np.linalg.norm(self.last_red-tcp)<.065 and self.bin is not None:
                    self.change('TRANSFER',t,visual_held=self.last_red.tolist())
                elif dt>5:
                    self.failure='Fruit did not follow the gripper in RGB observations';self.change('FAILED',t)
        elif self.phase=='TRANSFER':
            if self.bin is not None:
                point=self.bin+np.array([0,0,.13]);direction=np.r_[point[:2]-[obs.joints['base_x'],obs.joints['base_y']],0.]
                err=self.move_tool(point,direction,obs)
                if err<.016 and dt>2:self.change('RELEASE',t)
        elif self.phase=='RELEASE':
            self.grip=100.
            if dt>self.gripper_trajectory.duration+.45:self.change('RETRACT',t)
        elif self.phase=='RETRACT':
            self.arm_goal={n:0. for n in ARM};self.arm_goal['shoulder_pitch']=.22;self.arm_goal['wrist_pitch']=-.22
            error=max(abs(obs.joints[n]-self.arm_goal[n]) for n in ARM)
            if error<.06 and dt>2:self.change('VERIFY_BIN',t)
        elif self.phase=='VERIFY_BIN':
            if top_d is not None and bd is not None:
                x,y,bw,bh=bd.bbox;u,vv=top_d.uv
                if x-8<u<x+bw+8 and y-8<vv<y+bh+8:self.bin_seen_frames+=1
            if dt>2.5 and self.bin_seen_frames>=10:self.change('SUCCESS',t,visual_bin_confirmations=self.bin_seen_frames)
            elif dt>6:self.failure='No sustained RGB evidence of fruit in bin';self.change('FAILED',t)
        timeout=max(22.,2*self.lift_expected_duration+5.) if self.phase=='LIFT' else 22.
        if dt>timeout and self.phase not in ['SUCCESS','FAILED']:
            self.failure='Phase timeout';self.change('FAILED',t)
        opening=self.gripper_trajectory.command(self.grip,t)
        return Action(float(v),float(w),self.lift_goal,dict(self.arm_goal),float(opening))
