"""RGB-only tree-tag observations and bounded visual-navigation skills.

No full-scene model/data, simulator poses, depth or segmentation are accepted.
Robot camera extrinsics come from the robot-only kinematics and joint readings.
"""
from dataclasses import dataclass
import cv2
import numpy as np
from robot_kinematics import Kinematics

@dataclass(frozen=True)
class NavObservation:
    time: float
    joints: dict
    top_rgb: np.ndarray
    wrist_rgb: np.ndarray

class TreePerception:
    def __init__(self,config):
        self.cfg=config;self.kin=Kinematics()
        self.detector=cv2.aruco.ArucoDetector(cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_4X4_50))
    def observe(self,obs):
        self.kin.set_state(obs.joints);detections=[]
        side=self.cfg['marker_size_m'];half=side/2
        objects=np.array([[-half,half,0],[half,half,0],[half,-half,0],[-half,-half,0]],np.float32)
        for name,image in [('top',obs.top_rgb),('wrist',obs.wrist_rgb)]:
            h,w=image.shape[:2];f=h/(2*np.tan(np.deg2rad(self.cfg['camera_fovy_deg'][name])/2))
            K=np.array([[f,0,w/2],[0,f,h/2],[0,0,1.]])
            corners,ids,_=self.detector.detectMarkers(cv2.cvtColor(image,cv2.COLOR_RGB2GRAY))
            if ids is None:continue
            for polygon,id in zip(corners,ids.flatten()):
                pixels=polygon.reshape(4,2)
                if cv2.contourArea(pixels)<60:continue
                ok,r,t=cv2.solvePnP(objects,pixels,K,np.zeros(5),flags=cv2.SOLVEPNP_IPPE_SQUARE)
                if not ok or t[2,0]<=0:continue
                projection,_=cv2.projectPoints(objects,r,t,K,np.zeros(5))
                error=float(np.linalg.norm(projection.reshape(4,2)-pixels,axis=1).mean())
                if error>3:continue
                local_cv=t[:,0];local_mj=local_cv*np.array([1,-1,-1])
                base=(self.kin.camera_pose(name)@np.r_[local_mj,1])[:3]
                detections.append({'tree_id':int(id),'camera':name,'relative_position_m':base.tolist(),'range_xy_m':float(np.linalg.norm(base[:2])),'bearing_rad':float(np.arctan2(-base[0],base[1])),'reprojection_error_px':error,'marker_area_px':float(cv2.contourArea(pixels))})
        # Prefer the larger, less oblique image for each currently visible tree.
        best={}
        for d in detections:
            id=d['tree_id']
            if id not in best or d['marker_area_px']>best[id]['marker_area_px']:best[id]=d
        return best

class NavigateToTree:
    def __init__(self,tree_id,config,started):
        self.id=int(tree_id);self.cfg=config;self.started=started;self.stable=0.;self.lost=0.;self.last=started;self.v=0.;self.w=0.;self.done=False;self.failed=None;self.aligning=True
    def step(self,time,visible):
        dt=max(0.,time-self.last);self.last=time
        target=visible.get(self.id)
        if time-self.started>65:self.failed='skill_timeout'
        if target is None:
            self.lost+=dt;v=0.;w=.12 if self.lost<10 else 0.
            if self.lost>10:self.failed='target_not_visible'
        else:
            self.lost=0.;error=target['bearing_rad'];distance=target['range_xy_m']
            if self.aligning and abs(error)<.10:self.aligning=False
            elif not self.aligning and abs(error)>.22:self.aligning=True
            w=float(np.clip(2.5*error,-self.cfg['max_yaw_speed_rad_s'],self.cfg['max_yaw_speed_rad_s']))
            v=float(np.clip(.30*(distance-self.cfg['target_standoff_m']),0,self.cfg['max_base_speed_m_s'])*max(0.,np.cos(error))**2)
            if self.aligning:v=0.;self.v=0.
            if distance<self.cfg['target_standoff_m']+.055 and abs(error)<.12:
                self.stable+=dt;v=0.;w=0.
                if self.stable>1.2:self.done=True
            else:self.stable=0.
        if self.done or self.failed:v=w=0.
        self.v+=float(np.clip(v-self.v,-.10*dt,.10*dt))
        self.w+=float(np.clip(w-self.w,-.30*dt,.30*dt))
        # Loss of a visual target stops forward motion immediately.
        if target is None:self.v=0.
        return self.v,self.w
