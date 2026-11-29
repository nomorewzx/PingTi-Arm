"""Find low folded SO-ARM-style poses within unchanged CAD limits and guard."""
import json,sys,itertools
from pathlib import Path
import numpy as np,mujoco
HERE=Path(__file__).resolve().parent;STAGE=HERE.parent
sys.path.insert(0,str(STAGE))
from robot_safety import RobotSafety
cfg=json.loads((STAGE/'config.json').read_text());g=RobotSafety();records=[]
# Official rest image: upper arm backward near horizontal, forearm folded
# forward above it; wrist/gripper turned down. Match physical shape, not
# LeRobot normalized motor values (different calibration/model).
for shoulder,elbow,wrist,yaw in itertools.product([-.95,-1.1,-1.25,-1.4],[1.0,1.2,1.4],[1.1,1.4,1.7],[0.,.6,-.6,1.0,-1.0,1.4,-1.4,1.8,-1.8]):
 q={**cfg['arm_stow_pose'],'shoulder_pitch':shoulder,'elbow_pitch':elbow,'wrist_pitch':wrist,'base_yaw':yaw}
 r=g.state(q)
 if not r['clearance_satisfied']:continue
 ids=[i for i,p in enumerate(g.parts) if p['group'] in ['yaw','shoulder','elbow','wrist','roll','jaw']]
 pts=[]
 for i in ids:
  p=g.parts[i];bid=g.m.body(p['body']).id;v=np.asarray(g.convex[i].points());pts.append(v@g.d.xmat[bid].reshape(3,3).T+g.d.xpos[bid]+g.d.xmat[bid].reshape(3,3)@np.array(p['offset']))
 v=np.concatenate(pts);top=float(v[:,2].max());span=np.ptp(v,axis=0).tolist()
 # Prefer low height and small required pan, all pass same 8mm guard.
 score=top+.012*abs(yaw)+.05*abs(shoulder+1.3)+.03*abs(elbow-1.3)+.015*abs(wrist-1.5)
 records.append({'q':q,'clearance':r,'top_z_m':top,'arm_span_m':span,'score':score})
records.sort(key=lambda x:x['score']);(HERE/'safe_candidates.json').write_text(json.dumps(records,indent=2));print('SAFE',len(records));print(json.dumps(records[:12],indent=2))
