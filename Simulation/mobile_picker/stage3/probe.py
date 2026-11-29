import json,sys
from pathlib import Path
sys.path.insert(0,str(Path(__file__).resolve().parent.parent))
import mujoco,cv2,numpy as np
from natural_vision import NaturalTreePerception,Observation,bark_mask
HERE=Path(__file__).resolve().parent
cfg=json.loads((HERE/'config.json').read_text());m=mujoco.MjModel.from_xml_path(str(HERE/'scene.xml'));d=mujoco.MjData(m)
q=cfg['arm_navigation_pose']
for n,v in q.items():d.qpos[m.jnt_qposadr[m.joint(n).id]]=v;d.ctrl[m.actuator(n).id]=v
arm=[m.jnt_dofadr[m.joint(n).id] for n in q]
for _ in range(200):
 d.qfrc_applied[:]=0;d.qfrc_applied[arm]=d.qfrc_bias[arm];mujoco.mj_step(m,d)
r=mujoco.Renderer(m,height=480,width=640);images={}
for n in ['top','wrist','overview']:
 r.update_scene(d,camera=n);images[n]=r.render().copy();cv2.imwrite(str(HERE/f'probe_{n}.png'),cv2.cvtColor(images[n],cv2.COLOR_RGB2BGR))
p=NaturalTreePerception(cfg);actual={n:float(d.qpos[m.jnt_qposadr[m.joint(n).id]]) for n in q}
v=p.observe(Observation(float(d.time),actual,images['top'],images['wrist']));print(json.dumps({'diagnostics':p.last_diagnostics,'visible':v},indent=2))
for n in ['top','wrist']:cv2.imwrite(str(HERE/f'probe_{n}_bark.png'),bark_mask(images[n]))
(HERE/'probe_observation.json').write_text(json.dumps({'diagnostics':p.last_diagnostics,'visible':v},indent=2))
r.close()
