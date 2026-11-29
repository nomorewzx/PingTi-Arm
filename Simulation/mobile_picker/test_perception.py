"""Meaningful checks for RGB localization and the no-oracle input boundary."""
import ast
from pathlib import Path
import unittest
import cv2
import numpy as np
from controller import HarvestController,Observation
from vision import CameraFrame,detect,triangulate

HERE=Path(__file__).resolve().parent

def image_with_sphere(T,point,fovy=100):
    image=np.zeros((480,640,3),np.uint8)
    q=T[:3,:3].T@(np.array(point)-T[:3,3]);f=480/(2*np.tan(np.deg2rad(fovy)/2))
    u=int(round(320+f*q[0]/(-q[2])));v=int(round(240-f*q[1]/(-q[2])))
    if q[2]<0:cv2.circle(image,(u,v),max(3,int(round(f*.022/(-q[2])))),(220,10,8),-1)
    return CameraFrame(image,T,fovy)

class PerceptionTests(unittest.TestCase):
    def test_two_rgb_triangulation(self):
        a=np.eye(4);b=np.eye(4);a[0,3]=-.15;b[0,3]=.15
        point=np.array([.04,.03,-.70])
        frames=[image_with_sphere(T,point) for T in [a,b]]
        p=triangulate(frames,[detect(f) for f in frames])
        self.assertIsNotNone(p);self.assertLess(np.linalg.norm(p-point),.006)
    def test_black_images_do_not_trigger_approach(self):
        controller=HarvestController();q={n:0. for n in controller.kin.addr}
        q['shoulder_pitch']=.22;q['wrist_pitch']=-.22;q['gripper_moving']=.65
        controller.kin.set_state(q)
        frames={n:CameraFrame(np.zeros((480,640,3),np.uint8),controller.kin.camera_pose(n),110 if n=='top' else 100) for n in ['top','wrist']}
        for t in np.arange(0,3,.05):
            a=controller.step(Observation(float(t),q,frames['top'],frames['wrist']))
            self.assertEqual((a.forward_speed,a.yaw_speed,a.lift_height),(0.,0.,0.))
        self.assertEqual(controller.phase,'ACQUIRE');self.assertIsNone(controller.target)
    def test_robot_ik_model_has_no_orchard(self):
        c=HarvestController();names=[c.kin.model.body(i).name for i in range(c.kin.model.nbody)]
        self.assertFalse(any(any(x in n for x in ['fruit','basket','tree']) for n in names))
    def test_insertion_locks_static_visual_target(self):
        c=HarvestController();q={n:0. for n in c.kin.addr};q['shoulder_pitch']=.22;q['wrist_pitch']=-.22;q['gripper_moving']=.65
        c.kin.set_state(q);saved=np.array([.02,1.15,.93]);c.target=saved.copy();c.have_stereo=True;c.phase='INSERT'
        # A corrupted/occluded contour proposes a different center. It must not
        # pull the static map around during the last centimetres of insertion.
        frames={n:image_with_sphere(c.kin.camera_pose(n),saved+[.015,0,.02],110 if n=='top' else 100) for n in ['top','wrist']}
        c.step(Observation(.1,q,frames['top'],frames['wrist']))
        np.testing.assert_array_equal(c.target,saved)
    def test_controller_does_not_import_environment_or_oracle(self):
        for filename in ['controller.py','vision.py']:
            text=(HERE/filename).read_text();tree=ast.parse(text)
            imports=[]
            for node in ast.walk(tree):
                if isinstance(node,ast.Import):imports.extend(n.name for n in node.names)
                if isinstance(node,ast.ImportFrom):imports.append(node.module or '')
            self.assertFalse(set(imports)&{'run','build_scene','mujoco'})
            self.assertNotIn('scene_evaluation_only.json',text)
            self.assertNotIn('data.xpos',text)
        self.assertEqual(set(Observation.__dataclass_fields__),{'time','joints','top','wrist'})

if __name__=='__main__':unittest.main(verbosity=2)
