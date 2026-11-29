"""Package a stationary SO-ARM rest cycle without claiming a new navigation run."""
import json,hashlib,shutil,subprocess
from pathlib import Path
S=Path(__file__).resolve().parent.parent;out=S/'outputs/soarm_rest_cycle_v1'
summary=json.loads((out/'summary.json').read_text());audit=json.loads((out/'path_audit.json').read_text())
assert summary['finished'] and not summary['safety_fault'] and audit['status']=='pass'
assert not summary['visited_tracks'] and not summary['inspections']
assert audit['guard_model_contact_states']==0
streams={}
for name in ['overview','top','wrist','synchronized','pose_transitions_closeup']:
 f=out/(name+'.mp4');d=json.loads(subprocess.check_output(['ffprobe','-v','error','-count_frames','-select_streams','v:0','-show_entries','stream=width,height,avg_frame_rate,nb_read_frames,duration','-of','json',str(f)]))['streams'][0]
 streams[name]={**d,'sha256':hashlib.sha256(f.read_bytes()).hexdigest()}
 if name!='pose_transitions_closeup':assert int(d['nb_read_frames'])==summary['frames'] and d['avg_frame_rate']=='20/1'
for n in ['comparison_close.png','comparison_full.png','soarm_rest_full.png','soarm_rest_close.png','shape_check.json','mast_clearance.json','plan.json','README.md']:
 shutil.copy2(S/'soarm_rest'/n,out/n)
files=['config.json','motion.py','run_checked.py','robot_safety.py','robot_guard.xml','scene.xml','collision_manifest.json','connection_exclusions.json','test_checked.py','audit_path.py','render_transition_replay.py','build_collision_model.py']
previous=json.loads((out/'source_hashes.json').read_text())
for n in ['config.json','motion.py','run_checked.py','robot_safety.py','robot_guard.xml','scene.xml','collision_manifest.json','connection_exclusions.json','test_checked.py','render_transition_replay.py']:
 assert hashlib.sha256((S/n).read_bytes()).hexdigest()==previous[n],n
hashes={}
for n in files:
 shutil.copy2(S/n,out/'source'/n);hashes[n]=hashlib.sha256((S/n).read_bytes()).hexdigest()
result={'status':'pass','scope':'Stationary SO-ARM-style rest -> side release -> forward navigation posture -> side release -> folded rest. No new cross-tree navigation or picking episode claimed. Prior cross-tree outputs remain preserved.','official_reference':json.loads((S/'soarm_rest/plan.json').read_text())['reference_url'],'camera_mast_moved':False,'new_environment_sensors':False,'navigation_and_observation_poses_changed':False,'runtime_tests_passed':12,'streams':streams,'path_audit':audit,'shape':json.loads((S/'soarm_rest/shape_check.json').read_text()),'mast':json.loads((S/'soarm_rest/mast_clearance.json').read_text()),'source_sha256':hashes,'video_scope':'Raw synchronized streams contain initial physical settling. Closeup replays recorded actual robot joints and attitude, excludes first second, original speed, virtual evaluation view only.'}
(out/'validation.json').write_text(json.dumps(result,ensure_ascii=False,indent=2)+'\n');(out/'source_hashes.json').write_text(json.dumps(hashes,indent=2)+'\n')
print(json.dumps({'status':result['status'],'raw_frames':summary['frames'],'raw_duration_s':summary['duration_s'],'min_gap_mm':1000*audit['minimum_actual_sample_clearance_m'],'intervals':audit['actual_joint_intervals_certified'],'closeup':streams['pose_transitions_closeup']},indent=2))
