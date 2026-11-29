"""Synchronized rest-to-rest joint transitions with bounded derivatives."""
import math

def stow_navigation_route(cfg, release=True):
    """Use explicit release waypoints; reverse the same path for stowing."""
    route=[cfg['arm_stow_pose'],*cfg.get('arm_stow_release_waypoints',[]),cfg['arm_navigation_pose']]
    return [dict(q) for q in (route if release else reversed(route))]

class SmoothTransition:
    def __init__(self,start,goal,started,cfg):
        self.start=dict(start);self.goal=dict(goal);self.started=started
        delta=max(abs(goal[n]-start[n]) for n in goal)
        v=cfg['pose_transition_max_velocity_rad_s']*.90;a=cfg['pose_transition_max_acceleration_rad_s2']*.90
        self.duration=max(.5,1.875*delta/v,math.sqrt(5.773503*delta/a))
    def sample(self,time):
        s=min(1.,max(0.,(time-self.started)/self.duration));h=10*s**3-15*s**4+6*s**5
        return {n:self.start[n]+h*(self.goal[n]-self.start[n]) for n in self.goal}
    def complete(self,time):return time>=self.started+self.duration
