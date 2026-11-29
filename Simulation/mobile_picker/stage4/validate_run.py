"""Offline oracle evaluation. Never imported by the RGB controller."""
import argparse,hashlib,json,subprocess
from pathlib import Path
import cv2,mujoco,numpy as np
from scipy.spatial.transform import Rotation
HERE=Path(__file__).resolve().parent

def associate_facing_tree(sample,trees):
    """Post-run association: a nearby tree behind the robot is not its goal."""
    p=np.array(sample['position'][:2]);forward=Rotation.from_euler('xyz',sample['roll_pitch_yaw']).as_matrix()[:2,1];forward/=np.linalg.norm(forward)
    candidates=[]
    for tree in trees:
        delta=np.array(tree['position'])-p;distance=float(np.linalg.norm(delta));bearing=float(np.arccos(np.clip(delta@forward/max(distance,1e-9),-1,1)))
        if .65<distance<1.65 and bearing<.18:candidates.append((bearing,distance,tree))
    assert candidates,('No nearby tree in the actual forward stopping direction',sample)
    bearing,distance,tree=min(candidates,key=lambda x:x[0]);return tree,distance,bearing

def main(name, model_dir=HERE):
    out=model_dir/'outputs'/name;s=json.loads((out/'summary.json').read_text())
    assert s['finished'] and not s['stopped'] and s['safety_fault'] is None,s
    assert s['all_actual_intervals_certified'] and s['minimum_self_clearance_m']>=s['required_self_clearance_m']
    assert s['self_contact_frames']==0
    assert len(s['visited_tracks'])>=2 and len(set(s['visited_tracks']))==len(s['visited_tracks'])
    inspections=s['inspections'];assert len(inspections)>=2 and all(x['status']=='framed' for x in inspections)
    events=json.loads((out/'agent_events.json').read_text());private=json.loads((out/'evaluation_only.json').read_text());joints=json.loads((out/'joint_trace.json').read_text());scene=json.loads((HERE.parent/'stage3/evaluation_scene_only.json').read_text())
    cfg=json.loads((model_dir/'config.json').read_text());m=mujoco.MjModel.from_xml_path(str(model_dir/'scene.xml'));d=mujoco.MjData(m)
    result={'status':'pass','streams':{},'policy_boundary':'Only top/wrist RGB for environment perception; isolated robot FK + existing joints; no signs, renderer depth, world map or world poses into policy','IL_policy_implemented':False,'tree_visits':[],'canopy_framing':[]}
    for view in ['overview','top','wrist','synchronized']:
        file=out/(view+'.mp4');v=json.loads(subprocess.check_output(['ffprobe','-v','error','-count_frames','-select_streams','v:0','-show_entries','stream=width,height,avg_frame_rate,nb_read_frames,duration','-of','json',str(file)]))['streams'][0]
        assert int(v['nb_read_frames'])==s['frames'] and v['avg_frame_rate']==f'{s["fps"]}/1'
        result['streams'][view]={**v,'sha256':hashlib.sha256(file.read_bytes()).hexdigest()}
    visited={}
    for e in events:
        if 'command' in e:
            c=e['command']
            if c['skill'] in ['navigate_to_tree','inspect_canopy']:assert c['track_id'] in e['visible_track_ids']
            assert not any(k in c for k in ['tree_position','world_pose','fruit_position','row','column'])
        visit=e.get('skill_result',{})
        if visit.get('status')=='arrived':
            sample=min(private,key=lambda x:abs(x['time']-visit['time']))
            tree,distance,bearing=associate_facing_tree(sample,scene['trees'])
            visited[visit['track_id']]=tree['evaluation_id']
            result['tree_visits'].append({'track_id':visit['track_id'],'evaluation_tree':tree['evaluation_id'],'time_s':visit['time'],'true_trunk_distance_m':distance,'true_forward_bearing_error_deg':float(np.rad2deg(bearing))})
    assert len(set(visited.values()))>=2,'Must reach distinct physical trees'
    def project_all_fruit(tree,time):
        sample=min(private,key=lambda x:abs(x['time']-time));q=min(joints,key=lambda x:abs(x['time']-time))['joints']
        j=m.joint('base_free').id;a=int(m.jnt_qposadr[j]);d.qpos[a:a+3]=sample['position'];quat=Rotation.from_euler('xyz',sample['roll_pitch_yaw']).as_quat();d.qpos[a+3:a+7]=quat[[3,0,1,2]]
        for n,v in q.items():d.qpos[m.jnt_qposadr[m.joint(n).id]]=v
        mujoco.mj_forward(m,d);cam=m.camera('wrist').id;R=d.cam_xmat[cam].reshape(3,3);origin=d.cam_xpos[cam];h,w=480,640;f=h/(2*np.tan(np.deg2rad(cfg['camera_fovy_deg']['wrist'])/2))
        boxes=[];inside=0
        for fruit in [x for x in scene['fruits'] if x['tree']==tree]:
            center=np.array(fruit['position']);radius=m.geom(fruit['name']).size[0]
            corners=np.array([[x,y,z] for x in [-1,1] for y in [-1,1] for z in [-1,1]])*radius+center
            local=(corners-origin)@R*np.array([1,-1,-1]);uv=local[:,:2]/local[:,2:]*f+[w/2,h/2]
            box=[*uv.min(axis=0),*uv.max(axis=0)];boxes.append(box)
            inside+=int(np.all(local[:,2]>0) and box[0]>=0 and box[1]>=0 and box[2]<w and box[3]<h)
        boxes=np.array(boxes);bbox=[float(boxes[:,0].min()),float(boxes[:,1].min()),float(boxes[:,2].max()),float(boxes[:,3].max())]
        margin=min(bbox[0]/w,bbox[1]/h,(w-bbox[2])/w,(h-bbox[3])/h)
        return {'fruit_bounding_volumes_inside':inside,'total_fruit':len(boxes),'full_fruit_envelope_bbox_px':bbox,'full_fruit_envelope_margin_fraction':float(margin)}
    for inspection in inspections:
        ident=inspection['track_id'];tree=visited[ident]
        start=next(e['time'] for e in events if e.get('command',{}).get('skill')=='inspect_canopy' and e['command']['track_id']==ident)
        before=project_all_fruit(tree,start);after=project_all_fruit(tree,inspection['time'])
        hold=[project_all_fruit(tree,float(t)) for t in np.linspace(inspection['time']-1.,inspection['time'],6)]
        assert all(x['fruit_bounding_volumes_inside']==x['total_fruit'] for x in hold),(ident,hold)
        after['min_margin_during_last_second']=min(x['full_fruit_envelope_margin_fraction'] for x in hold)
        assert after['fruit_bounding_volumes_inside']==after['total_fruit'],(ident,after)
        assert after['full_fruit_envelope_margin_fraction']>.025,(ident,after)
        result['canopy_framing'].append({'track_id':ident,'evaluation_tree':tree,'before':before,'after':after,'RGB_measured_final':inspection['final']})
    assert s['wood_contact_frames']==0
    result['self_collision_summary']={k:s[k] for k in ['minimum_self_clearance_m','required_self_clearance_m','checked_actual_physics_states','all_actual_intervals_certified','self_contact_frames','camera_mast_moved']}
    result['dynamics']={k:s[k] for k in ['peak_roll_deg','peak_pitch_deg','vertical_base_range_m','wood_contact_frames']}
    result['scene']={k:scene[k] for k in ['rows','columns','row_spacing_m','in_row_spacing_m','terrain_height_range_m','leaf_count']}
    result['scope']='One marker-free two-view natural-stem episode, local visual servo, not general SLAM/obstacle avoidance or a real-hardware capability result. Fruit envelope evaluation includes occluded fruit, but does not imply those fruit become unoccluded.'
    (out/'validation.json').write_text(json.dumps(result,indent=2));print(json.dumps(result,indent=2))

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('name',nargs='?',default='checked_orchard_v3');main(p.parse_args().name)
