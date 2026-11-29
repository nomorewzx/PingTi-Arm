"""Nominal CAD opening convention; not an empirical finger-width calibration."""
import math

CAD_CLOSED_DEG=-12.0
CAD_OPEN_DEG=90.0

def opening_to_cad(opening_pct):
    if not math.isfinite(opening_pct) or not 0<=opening_pct<=100:
        raise ValueError('Nominal gripper opening must be 0..100 percent')
    return math.radians(CAD_CLOSED_DEG+(CAD_OPEN_DEG-CAD_CLOSED_DEG)*opening_pct/100)

def cad_to_opening(angle_rad):
    return (math.degrees(angle_rad)-CAD_CLOSED_DEG)/(CAD_OPEN_DEG-CAD_CLOSED_DEG)*100


class OpeningTrajectory:
    """Time-based continuous setpoint with zero endpoint velocity/acceleration.

    Goals may be any nominal opening percentage. Intermediate values are sent
    to the position actuator; actuator lag alone is not the motion profile.
    """
    def __init__(self, initial=100., duration=1.5):
        opening_to_cad(initial)
        if not math.isfinite(duration) or duration<=0:
            raise ValueError('Opening duration must be positive')
        self.start=self.goal=float(initial)
        self.started=0.
        self.duration=float(duration)

    def value(self, time):
        u=max(0.,min(1.,(time-self.started)/self.duration))
        if u==0.:return self.start
        if u==1.:return self.goal
        blend=u*u*u*(10.+u*(-15.+6.*u))
        value=self.start+(self.goal-self.start)*blend
        return max(min(self.start,self.goal),min(max(self.start,self.goal),value))

    def command(self, goal, time):
        opening_to_cad(goal)
        if goal!=self.goal:
            self.start=self.value(time)
            self.goal=float(goal)
            self.started=float(time)
        return self.value(time)
