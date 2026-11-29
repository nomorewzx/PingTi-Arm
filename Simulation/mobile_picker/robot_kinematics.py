"""IK has a robot-only MuJoCo model; no fruit or orchard bodies exist here."""
from pathlib import Path
import mujoco
import numpy as np
from scipy.optimize import least_squares

HERE=Path(__file__).resolve().parent
ARM=['base_yaw','shoulder_pitch','elbow_pitch','wrist_pitch','wrist_roll']

class Kinematics:
    def __init__(self, model_path=None):
        self.model=mujoco.MjModel.from_xml_path(str(model_path or HERE/'robot_kinematics.xml'))
        self.data=mujoco.MjData(self.model)
        self.addr={self.model.joint(i).name:int(self.model.jnt_qposadr[i]) for i in range(self.model.njnt)}
        self.ids=[self.model.joint(n).id for n in ARM]
        self.bounds=self.model.jnt_range[self.ids].copy()
        self.tcp_id=self.model.site('tcp').id
        self.forward_id=self.model.site('tool_forward').id
    def set_state(self,q):
        for n,v in q.items():
            if n in self.addr:self.data.qpos[self.addr[n]]=v
        mujoco.mj_forward(self.model,self.data)
    def tcp(self):return self.data.site_xpos[self.tcp_id].copy()
    def forward(self):
        v=self.data.site_xpos[self.forward_id]-self.tcp();return v/np.linalg.norm(v)
    def camera_pose(self,name):
        i=self.model.camera(name).id;T=np.eye(4);T[:3,:3]=self.data.cam_xmat[i].reshape(3,3);T[:3,3]=self.data.cam_xpos[i];return T
    def ik(self,target,direction,q):
        self.set_state(q)
        initial=np.array([q[n] for n in ARM]);direction=np.array(direction,dtype=float);direction/=np.linalg.norm(direction)
        def residual(a):
            for n,v in zip(ARM,a):self.data.qpos[self.addr[n]]=v
            mujoco.mj_forward(self.model,self.data)
            return np.r_[8*(self.tcp()-target),.25*(self.forward()-direction),.007*(a-initial)]
        candidates=[initial]
        if np.linalg.norm(residual(initial)[:3])>.2:
            candidates.extend([initial+np.array([0,.3,-.4,.3,0]),initial+np.array([0,-.4,.5,-.2,0])])
        best=None
        for seed in candidates:
            result=least_squares(residual,np.clip(seed,self.bounds[:,0]+1e-5,self.bounds[:,1]-1e-5),bounds=(self.bounds[:,0]+1e-5,self.bounds[:,1]-1e-5),max_nfev=80,ftol=1e-6,xtol=1e-6,gtol=1e-6)
            loss=np.linalg.norm(residual(result.x)[:3])
            if best is None or loss<best[0]:best=(loss,result.x.copy())
            if loss<.015:break
        self.set_state(q)
        return dict(zip(ARM,best[1])),best[0]/8
