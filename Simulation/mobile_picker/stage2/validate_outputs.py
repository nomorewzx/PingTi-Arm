"""Post-run evaluation only: stream synchronization and independent tree stops."""
import argparse
import hashlib
import json
from pathlib import Path
import subprocess
import numpy as np

HERE=Path(__file__).resolve().parent

def main(name):
    out=HERE/'outputs'/name;s=json.loads((out/'summary.json').read_text())
    assert s['finished'] and not s['stopped'],s
    assert s['visited_tree_ids']==[1,2],s
    result={'status':'pass','same_state_streams':True,'streams':{},'policy_boundary':'Two robot RGB views + robot joints/calibration; no simulated object/base poses or extra sensors','IL_policy_implemented':False}
    for view in ['overview','top','wrist','synchronized']:
        file=out/(view+'.mp4')
        data=json.loads(subprocess.check_output(['ffprobe','-v','error','-count_frames','-select_streams','v:0','-show_entries','stream=width,height,avg_frame_rate,nb_read_frames,duration','-of','json',str(file)]))['streams'][0]
        assert int(data['nb_read_frames'])==s['frames'] and data['avg_frame_rate']==f'{s["fps"]}/1',data
        result['streams'][view]={**data,'sha256':hashlib.sha256(file.read_bytes()).hexdigest()}
    events=json.loads((out/'agent_events.json').read_text());private=json.loads((out/'evaluation_only.json').read_text())
    trees={t['id']:np.array(t['position']) for t in json.loads((HERE/'evaluation_scene_only.json').read_text())['trees']}
    stops=[]
    for event in events:
        if 'command' in event:
            command=event['command']
            if command['skill']=='navigate_to_tree':assert command['tree_id'] in event['visible_tree_ids']
            assert not any(k in command for k in ['world_pose','tree_position','fruit_position'])
        elif event.get('skill_result',{}).get('status')=='arrived':
            visit=event['skill_result'];actual=min(private,key=lambda t:abs(t['time']-visit['time']))
            distance=float(np.linalg.norm(np.array(actual['position'][:2])-trees[visit['tree_id']]))
            assert .4<distance<1.05,(visit,distance)
            stops.append({'tree_id':visit['tree_id'],'time':visit['time'],'independent_true_trunk_distance_m':distance})
    assert len(stops)==2
    settled=[x for x in private if x['time']>.7]
    result['tree_stops']=stops
    result['base_dynamics']={'peak_roll_deg':s['peak_roll_deg'],'peak_pitch_deg':s['peak_pitch_deg'],'vertical_range_m':s['vertical_base_range_m'],'min_wheels_touching_ground':min(len(x['wheel_ground_contacts']) for x in settled),'max_wheels_touching_ground':max(len(x['wheel_ground_contacts']) for x in settled)}
    assert result['base_dynamics']['vertical_range_m']>.002,'The base should respond to terrain, not remain planar'
    result['scope']='One marker-assisted navigation episode on static rough terrain; not natural-feature navigation, generalized avoidance, IL picking or real-hardware validation'
    (out/'validation.json').write_text(json.dumps(result,indent=2));print(json.dumps(result,indent=2))

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('name',nargs='?',default='rgb_tree_hop_v3');main(p.parse_args().name)
