"""Platform trajectory limits and actual two-stage servo motion regressions."""
from pathlib import Path
import unittest
import mujoco
import numpy as np
from lift import LiftLimits,LiftTrajectory

HERE=Path(__file__).resolve().parent

class LiftTests(unittest.TestCase):
    def test_rise_lower_and_short_motion_obey_reference_limits(self):
        limits=LiftLimits()
        for start,goal in [(0,.3),(.3,0),(.1,.1001),(.2,.2)]:
            plan=LiftTrajectory(start,goal,1.,limits)
            states=[plan.sample(t) for t in np.linspace(1.,1+plan.duration+1,4001)]
            self.assertAlmostEqual(states[0].height,start)
            self.assertAlmostEqual(states[-1].height,goal)
            self.assertEqual(states[-1].velocity,0)
            self.assertLessEqual(max(abs(s.velocity) for s in states),limits.max_velocity_m_s)
            self.assertLessEqual(max(abs(s.acceleration) for s in states),limits.max_acceleration_m_s2)
            heights=np.array([s.height for s in states])
            self.assertTrue(np.all(np.diff(heights)*(1 if goal>=start else -1)>=-1e-12))
            self.assertGreaterEqual(heights.min(),min(start,goal)-1e-12)
            self.assertLessEqual(heights.max(),max(start,goal)+1e-12)
    def test_out_of_stroke_goal_is_rejected(self):
        for goal in [-.001,.301,float('nan')]:
            with self.assertRaises(ValueError):LiftTrajectory(0.,goal,0.)
    def test_actual_platform_speed_up_down_without_clipping_state(self):
        m=mujoco.MjModel.from_xml_path(str(HERE/'robot_kinematics.xml'));d=mujoco.MjData(m)
        limits=LiftLimits();lift=['lift_mid','lift_top']
        dofs=[m.jnt_dofadr[m.joint(n).id] for n in lift]
        # Static arm fixture through servo targets, not qpos/qvel overrides.
        for n in ['base_yaw','shoulder_pitch','elbow_pitch','wrist_pitch','wrist_roll','gripper_moving']:
            d.ctrl[m.actuator(n).id]=d.qpos[m.jnt_qposadr[m.joint(n).id]]
        mujoco.mj_forward(m,d)
        peak=0.;peak_acc=0.
        for goal in [.3,0.]:
            start=sum(d.qpos[m.jnt_qposadr[m.joint(n).id]] for n in lift)
            plan=LiftTrajectory(start,goal,float(d.time),limits);end=d.time+plan.duration+.8
            while d.time<end:
                ref=plan.sample(float(d.time)+m.opt.timestep)
                for n in lift:d.ctrl[m.actuator(n).id]=ref.height/2
                d.qfrc_applied[:]=d.qfrc_bias
                before=float(d.qvel[dofs].sum())
                mujoco.mj_step(m,d)
                peak=max(peak,abs(float(d.qvel[dofs].sum())))
                peak_acc=max(peak_acc,abs((float(d.qvel[dofs].sum())-before)/m.opt.timestep))
            height=sum(d.qpos[m.jnt_qposadr[m.joint(n).id]] for n in lift)
            self.assertLess(abs(height-goal),.0005)
        self.assertLessEqual(peak,limits.max_velocity_m_s+1e-6)
        self.assertLessEqual(peak_acc,limits.max_acceleration_m_s2+1e-4)
        print(f'Actual platform full-stroke rise/lower: peak {peak*1000:.4f} mm/s, acceleration {peak_acc*1000:.4f} mm/s^2')
    def test_policy_waits_for_stable_platform(self):
        from controller import HarvestController,Observation
        from vision import CameraFrame
        c=HarvestController();c.phase='LIFT';c.since=0.;c.lift_goal=.2;c.lift_expected_duration=10.
        q={n:0. for n in c.kin.addr};blank=CameraFrame(np.zeros((480,640,3),np.uint8),np.eye(4),100)
        q['lift_mid']=q['lift_top']=.0995
        c.step(Observation(9.9,q,blank,blank));self.assertEqual(c.phase,'LIFT')
        q['lift_mid']=q['lift_top']=.1
        c.step(Observation(10.2,q,blank,blank));self.assertEqual(c.phase,'LIFT')
        c.step(Observation(10.3,q,blank,blank));self.assertEqual(c.phase,'PREGRASP')

if __name__=='__main__':unittest.main(verbosity=2)
