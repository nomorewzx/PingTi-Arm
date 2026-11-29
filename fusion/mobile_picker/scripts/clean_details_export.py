import adsk.core,adsk.fusion,json,traceback
from pathlib import Path
app=adsk.core.Application.get();des=adsk.fusion.Design.cast(app.activeProduct);root=des.rootComponent;v=app.activeViewport;tm=adsk.fusion.TemporaryBRepManager.get()
OUT=Path('/Users/zxwang/repos/PingTi-Arm/fusion/mobile_picker');D=OUT/'details';D.mkdir(exist_ok=True)
def p(x,y,z):return adsk.core.Point3D.create(x/10,y/10,z/10)
def box(a,b):return tm.createBox(adsk.core.OrientedBoundingBox3D.create(p(*[(x+y)/2 for x,y in zip(a,b)]),adsk.core.Vector3D.create(1,0,0),adsk.core.Vector3D.create(0,1,0),*( [(y-x)/10 for x,y in zip(a,b)] )))
def cy(x,y,z0,z1,r):return tm.createCylinderOrCone(p(x,y,z0),r/10,p(x,y,z1),r/10)
def op(a,b,k):assert tm.booleanOperation(a,b,k);return a
oldcam=v.camera;oldvis=[(o,o.isLightBulbOn) for o in root.occurrences]
childvis=[]
def camera(target,eye,width,height):
 c=v.camera;c.cameraType=adsk.core.CameraTypes.OrthographicCameraType;c.target=p(*target);c.eye=p(*eye);c.upVector=adsk.core.Vector3D.create(0,0,1);c.isFitView=False;c.setExtents(width/10,height/10);v.camera=c;v.refresh()
def visible(prefixes):
 for o in root.occurrences:o.isLightBulbOn=o.name[:3] in prefixes

def snap(name,target,eye,w,h):
 camera(target,eye,w,h);assert v.saveAsImageFile(str(D/name),1500,1100)
try:
 hw=next(o.component for o in root.occurrences if o.name.startswith('08_'))
 childvis=[(o,o.isLightBulbOn) for o in hw.occurrences]
 def hardware(prefixes):
  for o in hw.occurrences:o.isLightBulbOn=o.name.startswith(tuple(prefixes))
 visible(['02_','04_','08_']);hardware(['下板M5x10','下板M5_T','角片M5','压脚','底盘','底架复装'])
 snap('lower_locator.png',(0,0,214),(300,-400,520),340,249)
 visible(['05_','08_']);hardware(['立柱上','上接口6x8'])
 snap('upper_pins.png',(0,0,634),(270,350,1000),235,172)
 visible(['02_','08_']);hardware(['底盘','底架复装','压脚'])
 snap('deck_datum.png',(0,0,195),(520,100,950),440,323)
 print('CLEAN_DETAIL_VIEWS_COMPLETE')
finally:
 for o,val in childvis:o.isLightBulbOn=val
 for o,val in oldvis:o.isLightBulbOn=val
 v.camera=oldcam;v.refresh()
exec((OUT/'scripts/verify_export.py').read_text(encoding='utf-8'))
assert report.get('status')=='verified_geometry'
exec((OUT/'scripts/finish_export.py').read_text(encoding='utf-8'))
assert res.get('f3d') and res.get('step')
print('DETAILS_AND_V6_EXPORT_COMPLETE')
