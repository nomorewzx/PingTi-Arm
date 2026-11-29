"""Wait for this physical cycle, then audit, render actual-joint replay and package."""
import time,subprocess,sys
from pathlib import Path
S=Path(__file__).resolve().parent.parent;O=S/'outputs/soarm_rest_cycle_v1'
started=time.monotonic()
while not (O/'summary.json').exists():
 if time.monotonic()-started>900:raise TimeoutError('Physical pose cycle did not complete')
 time.sleep(2)
print('Physical cycle finished; independent audit starting',flush=True)
subprocess.run([sys.executable,str(S/'audit_path.py'),'soarm_rest_cycle_v1'],check=True)
print('Independent audit passed; rendering recorded closeup',flush=True)
subprocess.run([sys.executable,str(S/'render_transition_replay.py'),'soarm_rest_cycle_v1'],check=True)
print('Recorded closeup finished; packaging',flush=True)
subprocess.run([sys.executable,str(S/'soarm_rest/finalize_cycle.py')],check=True)
