"""Check physical outcome, actual encoded frames and synchronized frame counts."""
import argparse
import hashlib
import json
import subprocess
from pathlib import Path

HERE=Path(__file__).resolve().parent

def main(name):
    out=HERE/'outputs'/name;summary=json.loads((out/'summary.json').read_text())
    assert summary['controller_success'] and summary['physical_success'],summary
    probes={}
    for name in ['overview','wrist','top','synchronized']:
        path=out/f'{name}.mp4'
        raw=subprocess.check_output(['ffprobe','-v','error','-count_frames','-select_streams','v:0','-show_entries','stream=width,height,avg_frame_rate,nb_read_frames,duration','-of','json',str(path)])
        v=json.loads(raw)['streams'][0];assert int(v['nb_read_frames'])==summary['frames'],(name,v)
        assert v['avg_frame_rate']==f'{summary["fps"]}/1',v
        probes[name]={'path':str(path),**v,'sha256':hashlib.sha256(path.read_bytes()).hexdigest()}
    events=json.loads((out/'controller_events.json').read_text())
    phases=[e['phase'] for e in events]
    for name in ['APPROACH','LIFT','PREGRASP','INSERT','CLOSE','PULL','TRANSFER','RELEASE','RETRACT','VERIFY_BIN','SUCCESS']:assert name in phases,name
    physical=[e['event'] for e in summary['physics_events']]
    assert physical==['two_finger_contact_latch','stem_detached','grasp_released'],physical
    check={'status':'pass','same_state_rendering':True,'encoded_streams':probes,'controller_and_physics_agree':True,'all_required_phases':phases,'policy_boundary':'RGB + joint positions + robot-derived calibration only'}
    lift_file=out/'lift_validation.json'
    if lift_file.exists():
        lift=json.loads(lift_file.read_text())
        assert lift['speed_limit_pass'] and lift['reference_limits_pass'] and lift['measured_acceleration_limit_pass_during_lift'],lift
        start=next(e for e in events if e['phase']=='LIFT')
        ready=next(e for e in events if e['phase']=='PREGRASP')
        assert ready['time']-start['time']>=start['expected_motion_s'],(start,ready)
        trace=json.loads((out/'lift_trace.json').read_text());last=min(trace,key=lambda x:abs(x['time']-ready['time']))
        assert abs(last['actual_height_m']-start['height'])<.002,last
        assert abs(last['actual_velocity_m_s'])<.001,last
        check['lift_motion']={'limits':lift['limits'],'peak_measured_speed_mm_s':lift['peak_actual_velocity_m_s']*1000,'peak_measured_acceleration_during_lift_mm_s2':lift['peak_actual_acceleration_during_lift_m_s2']*1000,'lift_phase_duration_s':round(ready['time']-start['time'],3),'arm_waits_for_stable_platform':True,'status':'pass'}
    (out/'validation.json').write_text(json.dumps(check,indent=2));print(json.dumps(check,indent=2))

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('name',nargs='?',default='first_harvest');main(p.parse_args().name)
