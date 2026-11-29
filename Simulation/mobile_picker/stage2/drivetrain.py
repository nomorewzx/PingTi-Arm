"""Bounded wheel-speed PI using motor feedback, no world-state feedback."""
import math

class WheelVelocityPI:
    def __init__(self,kp=2.,ki=8.,torque_limit=5.):
        self.kp=kp;self.ki=ki;self.limit=torque_limit;self.integral=0.
    def step(self,target,measured,dt):
        if not all(math.isfinite(x) for x in [target,measured,dt]) or dt<=0:raise ValueError('Invalid wheel feedback')
        if abs(target)<1e-8:self.integral=0.
        error=target-measured
        candidate=self.integral+error*dt
        raw=self.kp*error+self.ki*candidate
        if abs(raw)<=self.limit or raw*error<0:self.integral=candidate
        return max(-self.limit,min(self.limit,self.kp*error+self.ki*self.integral))
