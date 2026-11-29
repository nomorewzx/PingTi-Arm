"""RGB-only fruit/bin perception. No simulator or scene-state access."""
from dataclasses import dataclass
import cv2
import numpy as np

@dataclass(frozen=True)
class CameraFrame:
    rgb: np.ndarray
    world_from_camera: np.ndarray  # calibrated pose from robot kinematics/encoders
    fovy_deg: float

@dataclass(frozen=True)
class Detection:
    uv: np.ndarray
    area: float
    bbox: tuple
    contour: np.ndarray

def detect(frame,kind='fruit'):
    hsv=cv2.cvtColor(frame.rgb,cv2.COLOR_RGB2HSV)
    if kind=='fruit':
        mask=((hsv[:,:,0]<9)|(hsv[:,:,0]>172))&(hsv[:,:,1]>135)&(hsv[:,:,2]>45)
    else:
        mask=(hsv[:,:,0]>103)&(hsv[:,:,0]<126)&(hsv[:,:,1]>145)&(hsv[:,:,2]>65)
    mask=(mask.astype(np.uint8)*255)
    contours,_=cv2.findContours(mask,cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_NONE)
    ds=[]
    for c in contours:
        a=cv2.contourArea(c)
        if a<(6 if kind=='fruit' else 30):continue
        x,y,w,h=cv2.boundingRect(c)
        if kind=='fruit' and (w/h>2.3 or h/w>2.3):continue
        mo=cv2.moments(c)
        if mo['m00']==0:continue
        ds.append(Detection(np.array([mo['m10']/mo['m00'],mo['m01']/mo['m00']]),a,(x,y,w,h),c[:,0,:]))
    if kind=='bin' and ds:
        pts=np.concatenate([d.contour for d in ds]);x,y,w,h=cv2.boundingRect(pts)
        return Detection(np.array([x+w/2,y+h/2]),sum(d.area for d in ds),(x,y,w,h),pts)
    return max(ds,key=lambda d:d.area) if ds else None

def ray(frame,uv):
    h,w=frame.rgb.shape[:2];f=h/(2*np.tan(np.deg2rad(frame.fovy_deg)/2))
    local=np.array([(uv[0]-w/2)/f,-(uv[1]-h/2)/f,-1.])
    d=frame.world_from_camera[:3,:3]@local;d/=np.linalg.norm(d)
    return frame.world_from_camera[:3,3].copy(),d

def sphere_estimate(frame,detection,radius):
    c,d=ray(frame,detection.uv)
    rays=np.array([ray(frame,uv)[1] for uv in detection.contour])
    sin_angles=np.linalg.norm(np.cross(rays,d),axis=1)
    angular_radius=float(np.median(sin_angles))
    if angular_radius<1e-4:return None
    return c+d*(radius/angular_radius)

def triangulate(frames,detections):
    rays=[ray(f,d.uv) for f,d in zip(frames,detections) if d is not None]
    if len(rays)<2:return None
    A=np.zeros((3,3));b=np.zeros(3)
    for c,d in rays:
        p=np.eye(3)-np.outer(d,d);A+=p;b+=p@c
    if np.linalg.cond(A)>1500:return None
    x=np.linalg.solve(A,b)
    if any(np.dot(x-c,d)<.015 for c,d in rays):return None
    err=max(np.linalg.norm(np.cross(x-c,d)) for c,d in rays)
    return x if err<.04 else None

def plane_estimate(frame,detection,height):
    c,d=ray(frame,detection.uv)
    if abs(d[2])<.03:return None
    t=(height-c[2])/d[2]
    return c+t*d if t>0 else None
