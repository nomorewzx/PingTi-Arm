"""Trim only the one-second physics initialization, preserving all task motion."""
import argparse,hashlib,json,subprocess
from pathlib import Path
HERE=Path(__file__).resolve().parent

def main(name):
    out=HERE/'outputs'/name;task=out/'task';task.mkdir(exist_ok=True);summary=json.loads((out/'summary.json').read_text());removed=summary['fps'];result={'scope':'Only physics contact initialization [0,1) seconds excluded. All commanded stow/navigation/observation motion retained at original speed. Full unedited raw recordings and 200 Hz geometry audit retained.','excluded_initialization_frames':removed,'first_recorded_simulation_time_s':1.,'fps':summary['fps'],'frames':summary['frames']-removed,'streams':{}}
    for view in ['overview','top','wrist','synchronized']:
        source=out/(view+'.mp4');target=task/(view+'.mp4')
        subprocess.run(['ffmpeg','-hide_banner','-loglevel','error','-y','-i',str(source),'-vf',f'trim=start_frame={removed},setpts=PTS-STARTPTS','-an','-c:v','libx264','-preset','fast','-crf','18','-pix_fmt','yuv420p','-movflags','+faststart',str(target)],check=True)
        v=json.loads(subprocess.check_output(['ffprobe','-v','error','-count_frames','-select_streams','v:0','-show_entries','stream=width,height,avg_frame_rate,nb_read_frames,duration','-of','json',str(target)]))['streams'][0]
        assert int(v['nb_read_frames'])==result['frames'] and v['avg_frame_rate']==f'{summary["fps"]}/1'
        result['streams'][view]={**v,'sha256':hashlib.sha256(target.read_bytes()).hexdigest()}
    (task/'validation.json').write_text(json.dumps(result,indent=2));print(json.dumps(result,indent=2))

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('name',nargs='?',default='checked_orchard_v3');main(p.parse_args().name)
