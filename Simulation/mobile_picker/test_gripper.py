"""CAD jaw kinematics, nominal opening and fitted contact-patch regressions."""
from pathlib import Path
import unittest
import mujoco
import numpy as np
import trimesh
from trimesh.proximity import closest_point_naive
from gripper import opening_to_cad,cad_to_opening,OpeningTrajectory

HERE=Path(__file__).resolve().parent

class GripperTests(unittest.TestCase):
    def test_nominal_endpoints_and_round_trip(self):
        self.assertAlmostEqual(np.rad2deg(opening_to_cad(0)),-12)
        self.assertAlmostEqual(np.rad2deg(opening_to_cad(100)),90)
        for p in [0,25,50,75,100]:self.assertAlmostEqual(cad_to_opening(opening_to_cad(p)),p)
    def test_only_moving_finger_changes_with_jaw_joint(self):
        m=mujoco.MjModel.from_xml_path(str(HERE/'robot_kinematics.xml'));d=mujoco.MjData(m)
        snapshots=[]
        for opening in [0,100]:
            d.qpos[m.jnt_qposadr[m.joint('gripper_moving').id]]=opening_to_cad(opening)
            mujoco.mj_forward(m,d)
            snapshots.append({n:(d.geom(n).xpos.copy(),d.geom(n).xmat.copy()) for n in ['visual_roll_arm_0','visual_roll_black_0','visual_jaw_arm_0']})
        for n in ['visual_roll_arm_0','visual_roll_black_0']:
            for a,b in zip(snapshots[0][n],snapshots[1][n]):np.testing.assert_allclose(a,b,atol=1e-10)
        self.assertGreater(np.linalg.norm(snapshots[0]['visual_jaw_arm_0'][1]-snapshots[1]['visual_jaw_arm_0'][1]),1)
        for n in ['fixed_finger_pad','moving_finger_pad']:
            g=m.geom(n);self.assertEqual(g.rgba[3],0);self.assertTrue(g.contype[0] or g.conaffinity[0])
    def test_patch_contact_points_lie_on_cad_inner_faces(self):
        points=[('roll_arm_0.stl',[.00807055,.500,1.00150]),('jaw_arm_0.stl',[-.01654892,.500,1.00204])]
        for file,point in points:
            mesh=trimesh.load(HERE/'assets'/file,process=True)
            _,distance,_=closest_point_naive(mesh,np.array([point]));self.assertLess(distance[0],.0001)
    def test_smooth_commands_reach_intermediate_goals_without_steps(self):
        profile=OpeningTrajectory(initial=100.,duration=1.5)
        values=[profile.command(0.,float(t)) for t in np.arange(0,1.55,.05)]
        self.assertEqual(values[0],100.)
        self.assertAlmostEqual(values[-1],0.)
        self.assertGreater(len(set(round(v,5) for v in values)),25)
        self.assertTrue(np.all(np.diff(values)<=0))
        self.assertLess(np.max(np.abs(np.diff(values))),6.3)
        self.assertAlmostEqual(profile.command(40.,2.),0.)
        self.assertAlmostEqual(profile.command(40.,2.75),20.)
        self.assertAlmostEqual(profile.command(40.,3.5),40.)
    def test_policy_sends_a_ramp_and_waits_for_release(self):
        from controller import HarvestController,Observation
        from vision import CameraFrame
        c=HarvestController();q={n:0. for n in c.kin.addr}
        blank=CameraFrame(np.zeros((480,640,3),np.uint8),np.eye(4),100)
        c.phase='CLOSE'
        commands=[c.step(Observation(float(t),q,blank,blank)).gripper_opening_pct for t in np.arange(0,1.6,.05)]
        self.assertTrue(any(10<v<90 for v in commands))
        self.assertAlmostEqual(commands[-1],0.)
        c.phase='RELEASE';c.since=2.
        c.step(Observation(2.,q,blank,blank))
        halfway=c.step(Observation(2.75,q,blank,blank)).gripper_opening_pct
        self.assertAlmostEqual(halfway,50.)
        self.assertEqual(c.phase,'RELEASE')
        c.step(Observation(3.8,q,blank,blank));self.assertEqual(c.phase,'RELEASE')

if __name__=='__main__':unittest.main(verbosity=2)
