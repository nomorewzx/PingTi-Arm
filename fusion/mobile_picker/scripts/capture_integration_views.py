exec(open('/Users/zxwang/repos/PingTi-Arm/fusion/mobile_picker/scripts/integration_common.py',encoding='utf-8').read())
view=app.activeViewport

def camera(target,eye,width,height):
 c=view.camera;c.cameraType=adsk.core.CameraTypes.OrthographicCameraType;c.target=point(*target);c.eye=point(*eye);c.upVector=vector(0,0,1);c.isFitView=False;c.setExtents(width/10,height/10);view.camera=c;view.refresh()
def shot(name,target,eye,w,h):camera(target,eye,w,h);assert view.saveAsImageFile(str(OUT/name),1600,1250)
def pose(extended=False):
 for o in root.occurrences:
  if o.name.startswith(('03_','05_','06_','07_','10_')):o.isLightBulbOn=not extended
  if o.name.startswith('15_'):o.isLightBulbOn=extended
  if o.name.startswith('08_'):
   for x in o.component.occurrences:
    bb=bounds(x)
    if bb[0][2]>600:x.isLightBulbOn=not extended
  if o.name.startswith('14_'):
   for x in o.component.occurrences:
    if x.name.startswith('收回_h0'):x.isLightBulbOn=not extended
    if x.name.startswith('升起_h300'):x.isLightBulbOn=extended
try:
 view.visualStyle=adsk.core.VisualStyles.ShadedWithVisibleEdgesOnlyVisualStyle
 for o in root.allOccurrences:
  try:o.component.isJointsFolderLightBulbOn=False;o.component.isOriginFolderLightBulbOn=False;o.component.isConstructionFolderLightBulbOn=False
  except:pass
 root.isJointsFolderLightBulbOn=False
 pose(False);shot('integrated_overview_retracted.png',(0,90,610),(1700,2050,1450),1750,1367)
 shot('battery_compute_controller.png',(0,-5,270),(600,750,650),640,500)
 shot('battery_rear_mount.png',(0,-140,285),(550,-850,620),470,367)
 shot('compute_front_mount.png',(0,140,260),(550,850,650),470,367)
 shot('wrist_plugin_installed.png',(0,430,1030),(280,720,1250),270,211)
 shot('top_camera_support.png',(0,-35,1090),(350,450,1430),380,297)
 shot('dragchain_retracted.png',(120,0,440),(700,700,650),650,508)
 pose(True);shot('integrated_overview_extended.png',(0,90,770),(1800,2150,1650),2020,1578)
 shot('dragchain_extended.png',(120,0,600),(700,700,900),800,625)
 pose(False);camera((0,90,610),(1700,2050,1450),1750,1367)
 # Named camera views do not store the pose visibility; browser groups carry the endpoint reference.
 for name in ['集成总装_收回姿态']:
  try:existing=des.namedViews.itemByName(name)
  except:existing=None
  if not existing:des.namedViews.add(view.camera,name)
 save_json('capture_results_integration.json',{'result':'success','files':['integrated_overview_retracted.png','integrated_overview_extended.png','battery_compute_controller.png','wrist_plugin_installed.png','top_camera_support.png','dragchain_retracted.png','dragchain_extended.png'],'default_pose':'retracted','extended_pose':'Reference geometry, 300 mm top displacement; 150 mm per telescopic stage assumed'})
 note('INTEGRATION_CAPTURES_COMPLETE')
except:
 pose(False);note(traceback.format_exc());save_json('capture_error.json',{'error':traceback.format_exc()})
