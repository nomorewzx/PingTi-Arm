import ast,json,sys,unittest
from pathlib import Path
HERE=Path(__file__).resolve().parent
TEST_DATA=HERE/'testdata'
sys.path.insert(0,str(HERE.parent));sys.path.insert(0,str(HERE.parent/'stage2'))
import cv2,mujoco,numpy as np
from natural_vision import CameraGeometry,NaturalTreePerception,Observation
from natural_control import NavigateNaturalTree,JointSlew,WristFramer

class NaturalTests(unittest.TestCase):
    def setUp(self):self.cfg=json.loads((HERE/'config.json').read_text())
    def test_stereo_metric_geometry_at_different_wrist_poses(self):
        g=CameraGeometry(self.cfg)
        for pitch in [-.9,-1.2,-1.5]:
            q=self.cfg['arm_navigation_pose'].copy();q['wrist_pitch']=pitch;g.update(q)
            points=np.array([[-.4,1.4,.3],[.6,2.,.6],[0,3.,.9]])
            a,_=g.project(points,'top');b,_=g.project(points,'wrist')
            np.testing.assert_allclose(g.triangulate(a,b),points,atol=1e-6)
    def test_black_or_missing_second_rgb_does_not_invent_metric_targets(self):
        p=NaturalTreePerception(self.cfg);black=np.zeros((480,640,3),np.uint8)
        self.assertEqual(p.observe(Observation(0,self.cfg['arm_navigation_pose'],black,black)),{})
        sample=json.loads((TEST_DATA/'upper_stem.json').read_text())
        top=cv2.cvtColor(cv2.imread(str(TEST_DATA/'upper_stem_top.png')),cv2.COLOR_BGR2RGB)
        self.assertEqual(p.observe(Observation(.1,sample['joints'],top,black)),{})
    def test_visible_stem_near_upper_border_survives_terrain_pitch(self):
        sample=json.loads((TEST_DATA/'upper_stem.json').read_text())
        rgb=[cv2.cvtColor(cv2.imread(str(TEST_DATA/f'upper_stem_{n}.png')),cv2.COLOR_BGR2RGB) for n in ['top','wrist']]
        seen=NaturalTreePerception(self.cfg).observe(Observation(sample['time'],sample['joints'],*rgb))
        centered=[x for x in seen.values() if abs(x['bearing_rad'])<.15]
        self.assertTrue(centered,'A visible near-centered stem must not disappear due to its image height')
    def test_no_markers_or_environment_poses_in_perception_contract(self):
        self.assertEqual(set(Observation.__dataclass_fields__),{'time','joints','top_rgb','wrist_rgb'})
        for file in ['natural_vision.py','natural_control.py']:
            s=(HERE/file).read_text();tree=ast.parse(s);modules=[]
            for n in ast.walk(tree):
                if isinstance(n,ast.Import):modules.extend(x.name for x in n.names)
                if isinstance(n,ast.ImportFrom):modules.append(n.module)
            self.assertFalse(set(modules)&{'mujoco','build_scene','run_orchard'})
            for forbidden in ['aruco','evaluation_scene_only','xpos','cam_xpos','hfield_data']:self.assertNotIn(forbidden,s)
    def test_align_before_translate_and_stop_on_lost_natural_track(self):
        s=NavigateNaturalTree(1,self.cfg,0.)
        for t in np.arange(.05,1,.05):self.assertEqual(s.step(float(t),{1:{'bearing_rad':.6,'range_m':2.}})[0],0)
        for t in np.arange(1.,2.,.05):v,w=s.step(float(t),{1:{'bearing_rad':0.,'range_m':2.}})
        self.assertGreater(v,0);self.assertLessEqual(v,.1)
        self.assertEqual(s.step(2.,{})[0],0)
        s.step(7.,{});self.assertEqual(s.failed,'natural_target_lost')
    def test_arrival_requires_stability_and_timeout_is_failure(self):
        s=NavigateNaturalTree(1,self.cfg,0.)
        for t in np.arange(.1,1.,.1):s.step(float(t),{1:{'bearing_rad':0.,'range_m':1.09}})
        self.assertFalse(s.done)
        s.step(1.5,{1:{'bearing_rad':0.,'range_m':1.09}});self.assertTrue(s.done)
        s=NavigateNaturalTree(1,self.cfg,0.);s.step(91.,{1:{'bearing_rad':0.,'range_m':3.}});self.assertEqual(s.failed,'navigation_timeout')
    def test_joint_references_are_velocity_and_acceleration_limited(self):
        s=JointSlew(self.cfg['arm_navigation_pose'],self.cfg);s.set_goal({'wrist_pitch':-1.7});previous=0.
        for _ in range(1500):
            s.step(.005);v=s.v['wrist_pitch'];self.assertLessEqual(abs(v),.250001);self.assertLessEqual(abs(v-previous)/.005,.500001);previous=v
        self.assertAlmostEqual(s.q['wrist_pitch'],-1.7,places=5)
    def test_framing_accepts_interior_canopy_but_rejects_clipped_envelope(self):
        f=WristFramer(self.cfg,[0,1.05],0.);image=np.full((480,640,3),[95,100,75],np.uint8)
        cv2.ellipse(image,(320,240),(130,120),0,0,360,(20,95,15),-1);cv2.circle(image,(300,225),18,(195,15,8),-1)
        view=f.measure(image,self.cfg['arm_navigation_pose']);self.assertGreater(view['margin_fraction'],.20);self.assertGreater(view['red_pixels'],150)
        shifted=np.roll(image,-170,axis=0);view=f.measure(shifted,self.cfg['arm_navigation_pose']);self.assertLess(view['margin_fraction'],.065)
    def test_grid_orchard_no_signs_and_rough_contact_dynamics(self):
        data=json.loads((HERE/'evaluation_scene_only.json').read_text());self.assertEqual((data['rows'],data['columns']),(3,4));self.assertEqual(len(data['trees']),12)
        self.assertGreater(np.ptp(data['terrain_height_range_m']),.06)
        m=mujoco.MjModel.from_xml_path(str(HERE/'scene.xml'));self.assertEqual(m.joint('base_free').type,mujoco.mjtJoint.mjJNT_FREE)
        self.assertFalse(any('sign' in (m.geom(i).name or '') or 'tag_' in (m.geom(i).name or '') for i in range(m.ngeom)))
        for n in ['wheel_l_f','wheel_l_b','wheel_r_f','wheel_r_b']:np.testing.assert_allclose(m.actuator(n).ctrlrange,[-5,5])

if __name__=='__main__':unittest.main(verbosity=2)
