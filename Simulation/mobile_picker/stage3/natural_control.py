"""Bounded image-driven navigation and active wrist framing; no picking policy."""
import cv2
import numpy as np
from natural_vision import CameraGeometry,canopy_mask

class NavigateNaturalTree:
    def __init__(self,track_id,cfg,started):
        self.id=int(track_id);self.cfg=cfg;self.started=started;self.last=started;self.stable=0.;self.lost=0.;self.v=0.;self.w=0.;self.align=True;self.done=False;self.failed=None
    def step(self,time,visible):
        dt=max(0.,time-self.last);self.last=time;t=visible.get(self.id)
        if time-self.started>90:self.failed='navigation_timeout'
        if t is None:
            self.lost+=dt;v=0.;w=0.
            if self.lost>4:self.failed='natural_target_lost'
        else:
            self.lost=0.;e=t['bearing_rad'];distance=t['range_m']
            if self.align and abs(e)<.09:self.align=False
            elif not self.align and abs(e)>.23:self.align=True
            w=float(np.clip(2.5*e,-self.cfg['max_yaw_speed_rad_s'],self.cfg['max_yaw_speed_rad_s']))
            v=float(np.clip(.35*(distance-self.cfg['target_standoff_m']),0,self.cfg['max_base_speed_m_s']))
            if self.align:v=0.;self.v=0.
            if distance<self.cfg['target_standoff_m']+.07 and abs(e)<.12:
                self.stable+=dt;v=w=0.
                if self.stable>1.2:self.done=True
            else:self.stable=0.
        if self.done or self.failed:v=w=0.
        self.v+=float(np.clip(v-self.v,-.08*dt,.08*dt));self.w+=float(np.clip(w-self.w,-.30*dt,.30*dt))
        if t is None:self.v=0.
        return self.v,self.w

class JointSlew:
    def __init__(self,q,cfg):self.q=dict(q);self.v={k:0. for k in q};self.goal=dict(q);self.cfg=cfg
    def set_goal(self,q):self.goal.update(q)
    def step(self,dt):
        for n in self.q:
            error=self.goal[n]-self.q[n]
            a=self.cfg['arm_observation_accel_rad_s2']
            desired=float(np.sign(error)*min(4*abs(error),self.cfg['arm_observation_speed_rad_s'],.90*np.sqrt(2*a*abs(error))))
            self.v[n]+=float(np.clip(desired-self.v[n],-self.cfg['arm_observation_accel_rad_s2']*dt,self.cfg['arm_observation_accel_rad_s2']*dt))
            self.q[n]+=self.v[n]*dt
        return self.q.copy()

class WristFramer:
    """Use the visible target canopy's RGB envelope, never its hidden 3-D extent."""
    def __init__(self,cfg,relative_xy,started):
        self.cfg=cfg;self.xy=np.array(relative_xy);self.geom=CameraGeometry(cfg);self.started=started;self.last=started;self.stable=0.;self.lost=0.;self.done=False;self.failed=None;self.initial=None;self.latest=None
    def measure(self,rgb,q):
        h,w=rgb.shape[:2];self.geom.update(q,(h,w));mask,red=canopy_mask(rgb)
        # A wide image ROI is anchored to the visually triangulated stem bearing.
        uv,_=self.geom.project([*self.xy,1.25],'wrist');cx=float(np.clip(uv[0,0],w*.25,w*.75))
        mask[:,:max(0,int(cx-w*.43))]=0;mask[:,min(w,int(cx+w*.43)):]=0
        closed=cv2.morphologyEx(mask,cv2.MORPH_CLOSE,np.ones((13,13),np.uint8))
        count,lab,stats,_=cv2.connectedComponentsWithStats(closed)
        candidates=[i for i in range(1,count) if stats[i,4]>80]
        if not candidates:return None
        largest=max(stats[i,4] for i in candidates)
        selected=[i for i in candidates if stats[i,4]>max(80,largest*.05)]
        yy,xx=np.where(np.isin(lab,selected)&(mask>0))
        if len(xx)<120:return None
        x0,y0,x1,y1=int(xx.min()),int(yy.min()),int(xx.max()),int(yy.max())
        margin=min(x0/w,y0/h,(w-1-x1)/w,(h-1-y1)/h)
        coverage=float((x1-x0+1)*(y1-y0+1)/(w*h))
        return {'bbox_px':[x0,y0,x1,y1],'margin_fraction':float(margin),'center_error':[float(((x0+x1)/2-w/2)/w),float(((y0+y1)/2-h/2)/h)],'red_pixels':int(red[np.isin(lab,selected)].sum()),'visible_canopy_pixels':len(xx),'bbox_image_fraction':coverage}
    def step(self,time,rgb,q):
        dt=max(0,time-self.last);self.last=time;view=self.measure(rgb,q);self.latest=view
        if time-self.started>22:self.failed='framing_timeout'
        if view is None:
            self.lost+=dt
            if self.lost>3:self.failed='canopy_not_observed'
            return {}
        self.lost=0.
        if self.initial is None:self.initial=view.copy()
        x0,y0,x1,y1=view['bbox_px'];point=np.array([(x0+x1)/2,(y0+y1)/2]);h,w=rgb.shape[:2]
        error=point-np.array([w/2,h/2]);names=['base_yaw','wrist_pitch']
        # Estimate image Jacobian using only robot FK and the observed image ray.
        ray=np.linalg.inv(self.geom.K['wrist'])@np.r_[point,1.]
        depth=max(.4,float(np.linalg.norm(self.xy)-self.geom.T['wrist'][1,3]))
        landmark=(self.geom.T['wrist']@np.r_[ray*depth,1.])[:3]
        columns=[]
        for n in names:
            shifted=q.copy();shifted[n]+=.002;self.geom.update(shifted,(h,w));uv,_=self.geom.project(landmark,'wrist');columns.append((uv[0]-point)/.002)
        self.geom.update(q,(h,w));J=np.array(columns).T
        delta=-np.linalg.solve(J.T@J+4*np.eye(2),J.T@error)*.70
        goals={n:float(np.clip(q[n]+np.clip(d,-.30,.30),-1.86,1.86)) for n,d in zip(names,delta)}
        framed=view['margin_fraction']>.065 and max(abs(e) for e in view['center_error'])<.085 and view['red_pixels']>150
        self.stable=self.stable+dt if framed else 0.
        if self.stable>1.5:self.done=True
        return goals
