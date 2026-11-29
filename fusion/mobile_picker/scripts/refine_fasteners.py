import adsk.core,adsk.fusion,json,traceback
from pathlib import Path
app=adsk.core.Application.get();des=adsk.fusion.Design.cast(app.activeProduct);root=des.rootComponent;tm=adsk.fusion.TemporaryBRepManager.get();OUT=Path('/Users/zxwang/repos/PingTi-Arm/fusion/mobile_picker')
def p(x,y,z):return adsk.core.Point3D.create(x/10,y/10,z/10)
def cyl(x,y,z0,z1,r):return tm.createCylinderOrCone(p(x,y,z0),r/10,p(x,y,z1),r/10)
def axc(a,b,r):return tm.createCylinderOrCone(p(*a),r/10,p(*b),r/10)
def diff(a,b):assert tm.booleanOperation(a,b,adsk.fusion.BooleanTypes.DifferenceBooleanType);return a
def union(a,b):assert tm.booleanOperation(a,b,adsk.fusion.BooleanTypes.UnionBooleanType);return a
def replace(c,bodies,names):
 for b in list(c.bRepBodies):b.deleteMe()
 bf=c.features.baseFeatures.add();bf.startEdit()
 for b in bodies:c.bRepBodies.add(b,bf)
 bf.finishEdit()
 for b,n in zip(c.bRepBodies,names):b.name=n
report=[]
try:
 hw=next(o.component for o in root.occurrences if o.name.startswith('08_'))
 for o in hw.occurrences:
  name=o.name;c=o.component;b=c.bRepBodies.item(0);bb=b.boundingBox
  cx=(bb.minPoint.x+bb.maxPoint.x)*5;cy=(bb.minPoint.y+bb.maxPoint.y)*5
  if name.startswith('下板M5x12_T槽固定'):
   # head seats at Z215, 10 mm shaft ends at205; slot floor Z204.2.
   body=union(cyl(cx,cy,205,215,2.5),cyl(cx,cy,215,220,4.25))
   diff(body,cyl(cx,cy,218,221,1.5))
   w=diff(cyl(cx,cy,214,215,4.5),cyl(cx,cy,213.9,215.1,2.7))
   replace(c,[body,w],['M5x10_下板夹紧','M5薄垫片_9x5p4x1'])
   c.name=name.split(':')[0].replace('M5x12','M5x10_加1mm垫片')
   report.append({'component':c.name,'tip_z':205,'slot_floor_z':204.2,'nominal_clearance':.8})
  elif name.startswith('角片M5x10'):
   body=tm.copy(b);m=adsk.core.Matrix3D.create();m.translation=adsk.core.Vector3D.create(0,0,.05);tm.transform(body,m)
   w=diff(cyl(cx,cy,214,214.5,4.5),cyl(cx,cy,213.9,214.6,2.7))
   replace(c,[body,w],['M5x10_角片连接','M5薄垫片_9x5p4x0p5'])
   report.append({'component':name,'tip_z':204.5,'slot_floor_z':204.2,'nominal_clearance':.3})
  elif name.startswith('压脚侧面M5x10'):
   sign=1 if cx>0 else -1
   body=tm.copy(b);m=adsk.core.Matrix3D.create();m.translation=adsk.core.Vector3D.create(sign*.05,0,0);tm.transform(body,m)
   w=diff(axc((sign*94,cy,200),(sign*94.5,cy,200),4.5),axc((sign*93.9,cy,200),(sign*94.6,cy,200),2.7))
   replace(c,[body,w],['M5x10_压脚侧槽','M5薄垫片_9x5p4x0p5'])
   report.append({'component':name,'tip_abs_x':84.5,'slot_floor_abs_x':84.2,'nominal_clearance':.3})
 # Increase the lower-adapter counterbore to 9.4 mm for the 9 mm thin washer.
 lower=next(o.component for o in root.occurrences if o.name.startswith('04_'))
 c=lower.occurrences.item(0).component;b=c.bRepBodies.item(0);body=tm.copy(b)
 pts=[(x,y) for x in [-80,80] for y in [-40,40]]+[(x,y) for x in [-30,30] for y in [-70,70]]
 for x,y in pts:diff(body,cyl(x,y,214,219,4.7))
 replace(c,[body],['下转接板_三面止口_轨道复装裙边'])
 (OUT/'fastener_clearances.json').write_text(json.dumps(report,ensure_ascii=False,indent=2));print('Refined '+str(len(report))+' T-slot fasteners')
except:
 (OUT/'fastener_refinement_error.txt').write_text(traceback.format_exc());raise
