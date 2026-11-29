import adsk.core,adsk.fusion,json,traceback
from pathlib import Path
app=adsk.core.Application.get();des=adsk.fusion.Design.cast(app.activeProduct);root=des.rootComponent;tm=adsk.fusion.TemporaryBRepManager.get();OUT=Path('/Users/zxwang/repos/PingTi-Arm/fusion/mobile_picker')
res=[]
try:
 arm=next(o for o in root.occurrences if o.name.startswith('06_'))
 base=next(o for o in arm.component.occurrences if o.name.startswith('base_link'))
 tools=[]
 for b in base.bRepBodies:
  t=tm.copy(b);tm.transform(t,arm.transform2);tools.append(t)
 cradle=next(o for o in root.occurrences if o.name.startswith('07_'))
 for o in cradle.component.occurrences:
  if not o.name.startswith('机械臂底座压板_'):continue
  sign=-1 if '_-1:' in o.name else 1
  lo,hi=sorted([sign*36,sign*84])
  old=tm.createBox(adsk.core.OrientedBoundingBox3D.create(adsk.core.Point3D.create((lo+hi)/20,0,66.3),adsk.core.Vector3D.create(1,0,0),adsk.core.Vector3D.create(0,1,0),(hi-lo)/10,1.8,.6))
  hole=tm.createCylinderOrCone(adsk.core.Point3D.create(sign*7.6,0,65.9),.33,adsk.core.Point3D.create(sign*7.6,0,66.7),.33)
  assert tm.booleanOperation(old,hole,adsk.fusion.BooleanTypes.DifferenceBooleanType)
  for t in tools:assert tm.booleanOperation(old,tm.copy(t),adsk.fusion.BooleanTypes.DifferenceBooleanType)
  new=tm.copy(old)
  for t in tools:
   for dx,dy in [(0,0),(.2,0),(-.2,0),(0,.2),(0,-.2)]:
    q=tm.copy(t);m=adsk.core.Matrix3D.create();m.translation=adsk.core.Vector3D.create(dx/10,dy/10,.02);tm.transform(q,m)
    assert tm.booleanOperation(new,q,adsk.fusion.BooleanTypes.DifferenceBooleanType)
  pad=tm.copy(old);assert tm.booleanOperation(pad,tm.copy(new),adsk.fusion.BooleanTypes.DifferenceBooleanType)
  for oldbody in list(o.component.bRepBodies):oldbody.deleteMe()
  bf=o.component.features.baseFeatures.add();bf.startEdit()
  nb=o.component.bRepBodies.add(new,bf);nb.name='金属压板_接触面留0p2保护垫'
  if pad.volume>1e-6:
   pb=o.component.bRepBodies.add(pad,bf);pb.name='保护垫_0p2_试配'
  bf.finishEdit()
  res.append({'component':o.name,'pad_volume_mm3':pad.volume*1000})
 print(json.dumps(res,ensure_ascii=False));(OUT/'clamp_refinement.json').write_text(json.dumps(res,ensure_ascii=False,indent=2))
except:print(traceback.format_exc())
