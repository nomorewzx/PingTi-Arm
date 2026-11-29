import json,sys,math
from pathlib import Path
S=Path(__file__).resolve().parent.parent;sys.path.insert(0,str(S));from robot_safety import RobotSafety
c=json.loads((S/'config.json').read_text());g=RobotSafety();q={**c['arm_stow_pose'],'base_yaw':math.pi/2,'shoulder_pitch':-1.4,'elbow_pitch':1.4,'wrist_pitch':math.pi/2}
nav=c['arm_navigation_pose'];side={**nav,'base_yaw':q['base_yaw']}
r={'reference_url':'https://huggingface.co/docs/lerobot/main/assemble_so101#manual-calibration-of-follower-arm','reference_image':'https://huggingface.co/datasets/huggingface/documentation-images/resolve/main/lerobot/follower_rest.webp?raw=true','rest':q,'rest_state':g.state(q),'nav':nav,'direct':g.segment(q,nav),'via_side':[]}
for a,b in [(q,side),(side,nav),(nav,side),(side,q)]:r['via_side'].append({'start':a,'goal':b,**g.segment(a,b)})
(S/'soarm_rest/plan.json').write_text(json.dumps(r,ensure_ascii=False,indent=2));print(json.dumps(r,ensure_ascii=False,indent=2))
