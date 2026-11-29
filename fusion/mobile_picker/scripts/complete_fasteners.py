from pathlib import Path
import json
OUT=Path('/Users/zxwang/repos/PingTi-Arm/fusion/mobile_picker')
exec((OUT/'scripts/refine_fasteners.py').read_text())
fc=json.loads((OUT/'fastener_clearances.json').read_text())
assert len(fc)==20, 'Expected to refine 20 T-slot fasteners, got '+str(len(fc))
exec((OUT/'scripts/verify_export.py').read_text())
assert report.get('status')=='verified_geometry', 'Interface verification failed'
exec((OUT/'scripts/finish_export.py').read_text())
assert res.get('f3d') and res.get('step'), 'Native or STEP export failed'
print('ALL_FINAL_UPDATES_COMPLETE')
