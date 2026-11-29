"""Natural RGB feature perception. No orchard model, labels, depth or world pose.

Only calibrated robot camera kinematics and joint readings establish the
metric baseline. Scene features are matched in the two rendered RGB images.
"""
from dataclasses import dataclass
import cv2
import numpy as np
from scipy.optimize import linear_sum_assignment
from robot_kinematics import Kinematics

@dataclass(frozen=True)
class Observation:
    time:float
    joints:dict
    top_rgb:np.ndarray
    wrist_rgb:np.ndarray

def bark_mask(rgb):
    c=rgb.astype(float);r,g,b=c[...,0],c[...,1],c[...,2]
    mask=((r>1.24*g)&(g>1.12*b)&(r>25)&(r<210)).astype(np.uint8)*255
    return cv2.morphologyEx(mask,cv2.MORPH_CLOSE,np.ones((3,3),np.uint8))

def canopy_mask(rgb):
    c=rgb.astype(float);r,g,b=c[...,0],c[...,1],c[...,2]
    green=(g>1.40*r)&(g>1.45*b)&(g>24)
    red=(r>1.7*g)&(r>1.7*b)&(r>65)&(g<115)
    return ((green|red)*255).astype(np.uint8),red.astype(np.uint8)

class CameraGeometry:
    def __init__(self,cfg):self.cfg=cfg;self.kin=Kinematics(cfg.get('camera_kinematics_xml'));self.T={};self.K={};self.P={}
    def update(self,joints,shape=(480,640)):
        self.kin.set_state(joints);h,w=shape
        for name in ['top','wrist']:
            f=h/(2*np.tan(np.deg2rad(self.cfg['camera_fovy_deg'][name])/2))
            self.K[name]=np.array([[f,0,w/2],[0,f,h/2],[0,0,1.]])
            self.T[name]=self.kin.camera_pose(name)@np.diag([1,-1,-1,1])
            self.P[name]=self.K[name]@np.linalg.inv(self.T[name])[:3]
    def project(self,points,name):
        a=np.atleast_2d(points);uv=self.P[name]@np.c_[a,np.ones(len(a))].T
        return (uv[:2]/uv[2]).T,uv[2]
    def triangulate(self,a,b):
        X=cv2.triangulatePoints(self.P['top'],self.P['wrist'],np.asarray(a).T,np.asarray(b).T)
        return (X[:3]/X[3]).T

class NaturalTreePerception:
    def __init__(self,cfg):
        self.geom=CameraGeometry(cfg)
        self.sift=cv2.SIFT_create(nfeatures=1600,contrastThreshold=.009,edgeThreshold=15)
        self.matcher=cv2.BFMatcher(cv2.NORM_L2)
        self.previous_gray=None;self.tracks={};self.next_id=1;self.last_diagnostics={}
    @staticmethod
    def components(mask):
        n,labels,stats,_=cv2.connectedComponentsWithStats(mask)
        result=[]
        for i in range(1,n):
            x,y,w,h,area=stats[i]
            if area>=35 and h>=24 and h>w*.8:
                bottom=np.argwhere(labels[max(y,y+h-4):y+h]==i)
                if len(bottom)==0 or y+h>=mask.shape[0]-2:continue
                foot=np.array([float(np.median(bottom[:,1])),float(y+h-1)])
                result.append({'label':i,'bbox':[int(x),int(y),int(w),int(h)],'pixel':foot})
        return result,labels
    def observe(self,obs):
        self.geom.update(obs.joints,obs.top_rgb.shape[:2]);images={'top':obs.top_rgb,'wrist':obs.wrist_rgb}
        gray={n:cv2.cvtColor(im,cv2.COLOR_RGB2GRAY) for n,im in images.items()}
        masks={n:bark_mask(im) for n,im in images.items()}
        components,labels=self.components(masks['top'])
        wrist_components,_=self.components(masks['wrist'])
        key={};des={}
        for n in images:key[n],des[n]=self.sift.detectAndCompute(gray[n],cv2.dilate(masks[n],np.ones((9,9),np.uint8)))
        good=[]
        if all(des[n] is not None for n in images):
            for pair in self.matcher.knnMatch(des['top'],des['wrist'],k=2):
                if len(pair)==2 and pair[0].distance<.72*pair[1].distance:good.append(pair[0])
        points=np.zeros((0,3));valid=[];pixels=np.zeros((0,2));reproj=np.zeros(0)
        if good:
            a=np.array([key['top'][m.queryIdx].pt for m in good]);b=np.array([key['wrist'][m.trainIdx].pt for m in good])
            points=self.geom.triangulate(a,b)
            pa,za=self.geom.project(points,'top');pb,zb=self.geom.project(points,'wrist')
            reproj=np.maximum(np.linalg.norm(pa-a,axis=1),np.linalg.norm(pb-b,axis=1))
            valid=(za>0)&(zb>0)&(reproj<2.0)&(points[:,1]>0)&(np.linalg.norm(points[:,:2],axis=1)<13)&(points[:,2]>-.2)&(points[:,2]<1.0)
            pixels=a
        detections=[]
        # A natural semantic feature: where a visible stem meets the ground.
        # Match it across views by reprojection and a broad ground-height gate.
        # No trunk dimensions or fruit/tree world coordinates are used.
        foot_pairs={}
        if components and wrist_components:
            costs=np.full((len(components),len(wrist_components)),1e6);candidates={}
            for i,ca in enumerate(components):
                for j,cb in enumerate(wrist_components):
                    aa=np.array([ca['pixel']]);bb=np.array([cb['pixel']]);X=self.geom.triangulate(aa,bb)[0]
                    pa,za=self.geom.project(X,'top');pb,zb=self.geom.project(X,'wrist')
                    err=max(float(np.linalg.norm(pa-aa)),float(np.linalg.norm(pb-bb)))
                    if za[0]>0 and zb[0]>0 and err<3.0 and -.22<X[2]<.22 and .35<np.linalg.norm(X[:2])<12:
                        costs[i,j]=err+abs(X[2])*1.5;candidates[i,j]=(X,err)
            ri,ci=linear_sum_assignment(costs)
            for i,j in zip(ri,ci):
                if costs[i,j]<4:foot_pairs[i]=candidates[i,j]
        for component_index,component in enumerate(components):
            x,y,w,h=component['bbox']
            if len(points):
                ix=np.clip(np.rint(pixels[:,0]).astype(int),0,labels.shape[1]-1);iy=np.clip(np.rint(pixels[:,1]).astype(int),0,labels.shape[0]-1)
                region=cv2.dilate((labels==component['label']).astype(np.uint8),np.ones((11,11),np.uint8))
                selected=np.flatnonzero(valid & (region[iy,ix]>0))
            else:selected=[]
            if component_index in foot_pairs:
                foot,error=foot_pairs[component_index];center=foot[:2];count=1;method='natural_stem_ground_junction_two_view'
            elif len(selected)>=3:
                cloud=points[selected];center=np.median(cloud[:,:2],axis=0)
                keep=np.linalg.norm(cloud[:,:2]-center,axis=1)<.20
                if keep.sum()<3:continue
                center=np.median(cloud[keep,:2],axis=0);count=int(keep.sum());error=float(np.median(reproj[np.array(selected)[keep]]));method='sift_bark_two_view'
            else:continue
            detections.append({'relative_position_m':center.tolist(),'range_m':float(np.linalg.norm(center)),'bearing_rad':float(np.arctan2(-center[0],center[1])),'top_bbox':component['bbox'],'pixel':component['pixel'],'natural_feature_matches':count,'range_method':method,'sift_support':len(selected),'reprojection_error_px':error})
        # Track IDs are born from image detections; they are unrelated to the
        # construction/evaluation tree IDs or row/column coordinates.
        old_ids=[i for i,v in self.tracks.items() if obs.time-v['last_seen']<25.0]
        prediction={}
        if old_ids and self.previous_gray is not None:
            p=np.float32([self.tracks[i]['pixel'] for i in old_ids]).reshape(-1,1,2)
            q,status,_=cv2.calcOpticalFlowPyrLK(self.previous_gray,gray['top'],p,None,winSize=(31,31),maxLevel=3)
            for i,pt,ok in zip(old_ids,q.reshape(-1,2),status[:,0]):
                if ok:prediction[i]=pt
        assigned={}
        if old_ids and detections:
            cost=np.array([[np.linalg.norm(prediction.get(i,self.tracks[i]['pixel'])-v['pixel']) for v in detections] for i in old_ids])
            rr,cc=linear_sum_assignment(cost)
            for r,c in zip(rr,cc):
                if cost[r,c]<65:assigned[c]=old_ids[r]
        visible={}
        for c,det in enumerate(detections):
            ident=assigned.get(c)
            if ident is None:ident=self.next_id;self.next_id+=1
            self.tracks[ident]={'pixel':det['pixel'].copy(),'last_seen':obs.time}
            det={k:v for k,v in det.items() if k!='pixel'};det['track_id']=ident;visible[ident]=det
        self.previous_gray=gray['top'].copy()
        self.last_diagnostics={'top_keypoints':len(key['top']),'wrist_keypoints':len(key['wrist']),'ratio_matches':len(good),'geometric_matches':int(np.sum(valid)) if len(points) else 0,'detected_stems':len(visible)}
        return visible
