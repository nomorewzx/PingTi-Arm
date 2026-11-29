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
 assert app.activeDocument.dataFile.name=='Mobile_Picker_Assembly_A_20261028'
 # Correct the plate's floating hole: bottom datum pair lies along Y.
 frame=next(o.component for o in root.occurrences if o.name.startswith('02_'))
 foot=next(o.component for o in frame.occurrences if o.name.startswith('L型压脚_') and '(116, 120)' in o.name)
 if not foot.attributes.itemByName('MobilePicker','datum_slot_Y_corrected'):
  bb=foot.bRepBodies.item(0);body=tm.copy(bb)
  op(body,box((97,115,190),(107,125,194)),adsk.fusion.BooleanTypes.UnionBooleanType)
  for y in [119.5,120.5]:op(body,cy(102,y,189,195,3.05),adsk.fusion.BooleanTypes.DifferenceBooleanType)
  op(body,box((98.95,119.5,189),(105.05,120.5,195)),adsk.fusion.BooleanTypes.DifferenceBooleanType)
  bf=foot.features.baseFeatures.add();bf.startEdit();foot.bRepBodies.add(body,bf);bf.finishEdit();bb.deleteMe()
  foot.attributes.add('MobilePicker','datum_slot_Y_corrected','true')
  app.activeDocument.save('纠正底盘两销定位的浮动长孔方向：沿Y向两销连线；准备接口放大图')
 # Include only hardware relevant to each view, hiding top-level components only at first.
 visible(['01_','02_','03_','04_','08_'])
 snap('lower_installed.png',(0,0,222),(430,510,510),440,323)
 visible(['02_','04_','08_'])
 # Hide upper hardware for cropped, isolated lower assembly.
 snap('lower_locator.png',(0,0,214),(300,-400,520),340,249)
 visible(['03_','05_','06_','07_','08_'])
 snap('upper_installed.png',(0,0,650),(320,400,910),285,209)
 visible(['05_','08_'])
 snap('upper_pins.png',(0,0,634),(270,350,1000),235,172)
 # Isolated underside of the lower plate to expose rail skirts and bolt entry.
 visible(['04_','08_'])
 snap('lower_underside.png',(0,0,210),(270,360,-120),265,194)
 (D/'capture_results.json').write_text(json.dumps({'files':[x.name for x in D.glob('*.png')],'corrected_slot':'Y parallel to lower datum pair; upper remains X','version':app.activeDocument.dataFile.versionNumber},ensure_ascii=False,indent=2),encoding='utf-8')
 print('DETAIL_CAPTURES_COMPLETE')
except:
 (D/'capture_error.txt').write_text(traceback.format_exc(),encoding='utf-8');print(traceback.format_exc())
finally:
 for o,val in oldvis:
  if o.isValid:o.isLightBulbOn=val
 v.camera=oldcam;v.refresh()
