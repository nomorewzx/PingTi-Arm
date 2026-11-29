"""Closed-loop contracts, actuator bounds and camera-only environment inputs."""
import ast
import sys
from pathlib import Path
import unittest
sys.path.insert(0,str(Path(__file__).resolve().parent.parent))
import mujoco
import numpy as np
from navigation import NavigateToTree,TreePerception,NavObservation
from drivetrain import WheelVelocityPI
from policy_ports import ILPickingPort
import json

HERE=Path(__file__).resolve().parent

class NavigationTests(unittest.TestCase):
    def setUp(self):self.cfg=json.loads((HERE/'config.json').read_text())
    def test_terrain_model_has_free_base_and_contact_wheels(self):
        m=mujoco.MjModel.from_xml_path(str(HERE/'scene.xml'))
        self.assertEqual(m.joint('base_free').type,mujoco.mjtJoint.mjJNT_FREE)
        self.assertFalse(any(m.joint(i).name in ['base_x','base_y','base_heading'] for i in range(m.njnt)))
        self.assertEqual(m.nhfield,1)
        for n in ['wheel_l_f','wheel_l_b','wheel_r_f','wheel_r_b']:
            self.assertEqual(m.geom(n+'_contact').contype[0],1)
            np.testing.assert_allclose(m.actuator(n).ctrlrange,[-5,5])
    def test_unseen_target_stops_forward_motion(self):
        skill=NavigateToTree(1,self.cfg,0.)
        obs={1:{'bearing_rad':0.,'range_xy_m':2.}}
        for t in np.arange(.05,1,.05):v,w=skill.step(float(t),obs)
        self.assertGreater(v,0);self.assertLessEqual(v,.10)
        v,w=skill.step(1.,{});self.assertEqual(v,0.)
    def test_arrival_needs_sustained_rgb_proximity(self):
        skill=NavigateToTree(1,self.cfg,0.);obs={1:{'bearing_rad':0.,'range_xy_m':.66}}
        skill.step(.1,obs);self.assertFalse(skill.done)
        for t in np.arange(.2,1.7,.1):skill.step(float(t),obs)
        self.assertTrue(skill.done)
    def test_large_bearing_turns_before_forward_motion(self):
        skill=NavigateToTree(1,self.cfg,0.)
        for t in np.arange(.05,1,.05):
            v,w=skill.step(float(t),{1:{'bearing_rad':.8,'range_xy_m':2.}})
            self.assertEqual(v,0.)
        self.assertGreater(w,0.)
        v,w=skill.step(1.,{1:{'bearing_rad':.05,'range_xy_m':2.}})
        self.assertGreater(v,0.)
    def test_black_rgb_produces_no_landmarks(self):
        perception=TreePerception(self.cfg);image=np.zeros((480,640,3),np.uint8)
        self.assertEqual(perception.observe(NavObservation(0.,self.cfg['arm_navigation_pose'],image,image)),{})
    def test_wheel_pi_is_bounded_and_brakes_at_stop(self):
        pi=WheelVelocityPI()
        for _ in range(1000):self.assertLessEqual(abs(pi.step(100,0,.005)),5.)
        self.assertLessEqual(pi.step(0,.5,.005),0.)
    def test_physical_tire_contacts_actually_turn_the_free_chassis(self):
        m=mujoco.MjModel.from_xml_path(str(HERE/'scene.xml'));m.hfield_data[:]=.5;d=mujoco.MjData(m)
        for n,v in self.cfg['arm_navigation_pose'].items():d.qpos[m.jnt_qposadr[m.joint(n).id]]=v;d.ctrl[m.actuator(n).id]=v
        names=['wheel_l_f','wheel_l_b','wheel_r_f','wheel_r_b'];pi={n:WheelVelocityPI() for n in names}
        arm=[m.jnt_dofadr[m.joint(n).id] for n in self.cfg['arm_navigation_pose']]
        mujoco.mj_forward(m,d)
        for step in range(600):
            yaw=min(.25,step*.005*.3)
            for n in names:
                target=-((-1 if '_l_' in n else 1)*yaw*.348/2)/.075
                d.ctrl[m.actuator(n).id]=pi[n].step(target,float(d.qvel[m.jnt_dofadr[m.joint(n).id]]),.005)
            d.qfrc_applied[:]=0;d.qfrc_applied[arm]=d.qfrc_bias[arm];mujoco.mj_step(m,d)
        self.assertGreater(abs(float(d.qpos[6])),.05)
    def test_policy_has_no_full_scene_import(self):
        source=(HERE/'navigation.py').read_text();tree=ast.parse(source)
        modules=[]
        for node in ast.walk(tree):
            if isinstance(node,ast.Import):modules.extend(x.name for x in node.names)
            elif isinstance(node,ast.ImportFrom):modules.append(node.module)
        self.assertFalse(set(modules)&{'mujoco','run_navigation','build_scene'})
        self.assertNotIn('evaluation_scene_only',source)
        self.assertNotIn('xpos',source)
        self.assertEqual(set(NavObservation.__dataclass_fields__),{'time','joints','top_rgb','wrist_rgb'})
    def test_il_is_not_implemented(self):
        with self.assertRaises(NotImplementedError):ILPickingPort().act(None)

if __name__=='__main__':unittest.main(verbosity=2)
