"""Platform-height trajectory limits, independent of the orchard environment."""
from dataclasses import asdict,dataclass
import math

@dataclass(frozen=True)
class LiftLimits:
    max_velocity_m_s: float=.020
    max_acceleration_m_s2: float=.040
    stroke_m: float=.300
    planning_margin: float=.95
    source: str='User-approved provisional simulation assumptions; not vendor specifications'

    def __post_init__(self):
        values=[self.max_velocity_m_s,self.max_acceleration_m_s2,self.stroke_m,self.planning_margin]
        if not all(math.isfinite(x) and x>0 for x in values) or self.planning_margin>1:
            raise ValueError('Lift limits must be finite, positive; planning margin <= 1')

    def to_dict(self):return asdict(self)

@dataclass(frozen=True)
class LiftState:
    height: float
    velocity: float
    acceleration: float

class LiftTrajectory:
    """Rest-to-rest motion with cosine velocity ramps and optional cruise.

    The two 150 mm stages each receive half of the sampled platform reference.
    Sample at physics rate rather than holding a distant target at video rate.
    The margin reserves room for the simulated servo's tracking transients.
    """
    def __init__(self,start,goal,started,limits=None):
        self.limits=limits or LiftLimits()
        if not all(math.isfinite(x) for x in [start,goal,started]):raise ValueError('Nonfinite lift motion')
        if not -.000001<=start<=self.limits.stroke_m+.000001 or not 0<=goal<=self.limits.stroke_m:
            raise ValueError('Lift goal must lie within platform stroke')
        self.start=min(self.limits.stroke_m,max(0.,float(start)))
        self.goal=float(goal);self.started=float(started)
        self.distance=abs(self.goal-self.start);self.sign=1. if goal>=self.start else -1.
        self.acceleration=self.limits.max_acceleration_m_s2*self.limits.planning_margin
        velocity=self.limits.max_velocity_m_s*self.limits.planning_margin
        self.peak_velocity=min(velocity,math.sqrt(2*self.distance*self.acceleration/math.pi))
        self.ramp_time=math.pi*self.peak_velocity/(2*self.acceleration)
        self.cruise_time=max(0.,self.distance/self.peak_velocity-self.ramp_time) if self.peak_velocity else 0.
        self.duration=2*self.ramp_time+self.cruise_time

    def sample(self,time):
        t=time-self.started
        if t<=0 or self.distance==0:return LiftState(self.start,0.,0.)
        if t>=self.duration:return LiftState(self.goal,0.,0.)
        a=self.acceleration;v=self.peak_velocity;ta=self.ramp_time
        if t<ta:
            angle=math.pi*t/ta
            x=.5*v*(t-ta/math.pi*math.sin(angle));speed=.5*v*(1-math.cos(angle));acc=.5*v*math.pi/ta*math.sin(angle)
        elif t<ta+self.cruise_time:
            x=.5*v*ta+v*(t-ta);speed=v;acc=0.
        else:
            remaining=self.duration-t
            angle=math.pi*remaining/ta
            x=self.distance-.5*v*(remaining-ta/math.pi*math.sin(angle));speed=.5*v*(1-math.cos(angle));acc=-.5*v*math.pi/ta*math.sin(angle)
        return LiftState(self.start+self.sign*x,self.sign*speed,self.sign*acc)
