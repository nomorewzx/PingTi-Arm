import json,sys,unittest
from pathlib import Path
HERE=Path(__file__).resolve().parent;sys.path.insert(0,str(HERE.parent));sys.path.insert(0,str(HERE.parent/'stage3'))
import mujoco,numpy as np,cv2
from robot_safety import RobotSafety
from motion import SmoothTransition,stow_navigation_route
from natural_vision import Observation

class CheckedTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):cls.guard=RobotSafety();cls.cfg=json.loads((HERE/'config.json').read_text())
    def test_old_pose_is_rejected_for_camera_mast_interference(self):
        q=json.loads((HERE.parent/'stage3/config.json').read_text())['arm_navigation_pose'];r=self.guard.state(q)
        self.assertFalse(r['clearance_satisfied']);self.assertTrue(any('相机立杆' in n for n in r['pair']))
    def test_all_three_new_poses_clear_all_included_pairs(self):
        for name in ['arm_stow_pose','arm_navigation_pose','arm_observation_seed']:
            self.assertGreaterEqual(self.guard.state(self.cfg[name])['minimum_clearance_m'],.008)
    def test_safe_endpoints_do_not_hide_collision_in_between(self):
        q=json.loads((HERE.parent/'stage3/config.json').read_text())['arm_navigation_pose'];q['gripper_moving']=0
        a={**q,'base_yaw':-1.0};b={**q,'base_yaw':1.0}
        self.assertTrue(self.guard.state(a)['clearance_satisfied']);self.assertTrue(self.guard.state(b)['clearance_satisfied'])
        self.assertFalse(self.guard.segment(a,b)['safe'])
    def test_transitions_certify_full_intervals(self):
        routes=[stow_navigation_route(self.cfg),stow_navigation_route(self.cfg,False),[self.cfg['arm_navigation_pose'],self.cfg['arm_observation_seed']],[self.cfg['arm_observation_seed'],self.cfg['arm_navigation_pose']]]
        for route in routes:
            for a,b in zip(route,route[1:]):
                r=self.guard.segment(a,b);self.assertTrue(r['safe']);self.assertGreater(r['checked_states'],3);self.assertEqual(r['certified_clearance_m'],.008)
    def test_folded_rest_needs_side_release_before_panning_forward(self):
        self.assertFalse(self.guard.segment(self.cfg['arm_stow_pose'],self.cfg['arm_navigation_pose'])['safe'])
        self.assertEqual(stow_navigation_route(self.cfg,False),list(reversed(stow_navigation_route(self.cfg))))
        route=stow_navigation_route(self.cfg)
        self.assertEqual(route[0]['base_yaw'],route[1]['base_yaw'])
        self.assertEqual(route[1]['shoulder_pitch'],route[-1]['shoulder_pitch'])
        self.assertGreater(abs(route[0]['base_yaw']),1.5)
        self.assertLess(route[0]['shoulder_pitch'],-1.3)
    def test_quintic_reference_speed_acceleration_and_rest_endpoints(self):
        p=SmoothTransition(self.cfg['arm_stow_pose'],self.cfg['arm_navigation_pose'],0.,self.cfg)
        t=np.arange(0,p.duration+.02,.005);q=np.array([list(p.sample(float(s)).values()) for s in t]);v=np.diff(q,axis=0)/.005;a=np.diff(v,axis=0)/.005
        self.assertLessEqual(abs(v).max(),.250001);self.assertLessEqual(abs(a).max(),.500001)
        self.assertLess(abs(v[0]).max(),.0001);self.assertLess(abs(v[-1]).max(),.0001)
    def test_rigid_pair_clearance_is_invariant_to_shared_arm_motion(self):
        q=self.cfg['arm_navigation_pose'];dist=[]
        for w in [-1.425,-1.525,-1.6125,-1.75,-1.8]:dist.append(self.guard.state({**q,'wrist_pitch':w})['minimum_clearance_m'])
        self.assertLess(np.ptp(dist),1e-7)
    def test_all_native_parts_covered_and_yaw_mast_pair_not_excluded(self):
        self.assertEqual(len(self.guard.parts),369);pairs={tuple(sorted(x)) for x in self.guard.pairs.tolist()}
        mast=[p['id'] for p in self.guard.parts if '+2020相机立杆_L500:' in p['name']];yaw=[p['id'] for p in self.guard.parts if p['group']=='yaw']
        self.assertTrue(all(tuple(sorted([a,b])) in pairs for a in mast for b in yaw))
        self.assertTrue(self.guard.m.opt.disableflags & int(mujoco.mjtDisableBit.mjDSBL_FILTERPARENT))
    def test_fixed_camera_support_and_intrinsics_unchanged(self):
        old=mujoco.MjModel.from_xml_path(str(HERE.parent/'stage3/scene.xml'));new=mujoco.MjModel.from_xml_path(str(HERE/'scene.xml'))
        for name in ['top','wrist']:
            np.testing.assert_allclose(old.camera(name).pos,new.camera(name).pos);np.testing.assert_allclose(old.camera(name).quat,new.camera(name).quat);np.testing.assert_allclose(old.camera(name).fovy,new.camera(name).fovy)
        for i in range(old.ngeom):
            name=old.geom(i).name or ''
            if name.startswith('visual_lift_top_'):
                np.testing.assert_allclose(old.geom(i).pos,new.geom(name).pos);np.testing.assert_allclose(old.geom(i).quat,new.geom(name).quat)
    def test_robot_guard_has_no_orchard_truth_and_rgb_contract_unchanged(self):
        self.assertFalse(any('tree' in (self.guard.m.body(i).name or '') for i in range(self.guard.m.nbody)))
        self.assertEqual(set(Observation.__dataclass_fields__),{'time','joints','top_rgb','wrist_rgb'})
        source=(HERE/'robot_safety.py').read_text();self.assertNotIn('evaluation_scene_only',source);self.assertNotIn('stage3/scene.xml',source)
    def test_valid_rgb_view_can_be_held_when_further_centering_is_unsafe(self):
        from natural_control import WristFramer
        test_data=HERE/'testdata'
        sample=json.loads((test_data/'held_canopy.json').read_text())
        q=sample['joints']
        self.assertTrue(self.guard.state(q)['clearance_satisfied'])
        self.assertFalse(self.guard.state(sample['rejected_goal'])['clearance_satisfied'])
        image=cv2.cvtColor(cv2.imread(str(test_data/'held_canopy.png')),cv2.COLOR_BGR2RGB)
        framer=WristFramer(self.cfg,sample['relative_position_m'],0.)
        for t in np.arange(0,2.,.05):framer.step(float(t),image,q)
        self.assertTrue(framer.done,'Holding an already valid view must satisfy inspection without an unsafe centering move')
    def test_post_run_tree_association_uses_heading_not_a_closer_tree_behind(self):
        from validate_run import associate_facing_tree
        sample={'position':[-2.1711302299206103,1.4703365487637943,0.], 'roll_pitch_yaw':[0.,0.,np.deg2rad(73.69903515855603)]}
        trees=[{'evaluation_id':'previous','position':[-1.1,1.8]},{'evaluation_id':'target','position':[-3.3,1.8]}]
        nearest=min(trees,key=lambda t:np.linalg.norm(np.array(t['position'])-sample['position'][:2]))
        self.assertEqual(nearest['evaluation_id'],'previous')
        tree,distance,bearing=associate_facing_tree(sample,trees)
        self.assertEqual(tree['evaluation_id'],'target');self.assertLess(bearing,.01)

if __name__=='__main__':unittest.main(verbosity=2)
