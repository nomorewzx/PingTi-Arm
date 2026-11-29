import adsk.core,adsk.fusion
from pathlib import Path
app=adsk.core.Application.get();des=adsk.fusion.Design.cast(app.activeProduct);root=des.rootComponent
OUT=Path('/Users/zxwang/repos/PingTi-Arm/fusion/mobile_picker')
c=next(o.component for o in root.occurrences if o.name.startswith('07_'))
for o in c.occurrences:
 if o.name.startswith('机械臂底座压板_'):
  for b in o.component.bRepBodies:b.name='保护垫_0p2_试配' if b.volume<.1 else '金属压板_接触面留0p2保护垫'
exec((OUT/'scripts/verify_export.py').read_text())
assert report.get('status')=='verified_geometry','Interface geometry verification not passed'
exec((OUT/'scripts/finish_export.py').read_text())
