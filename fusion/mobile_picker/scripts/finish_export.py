import adsk.core,adsk.fusion,json,traceback
from pathlib import Path
app=adsk.core.Application.get();des=adsk.fusion.Design.cast(app.activeProduct);root=des.rootComponent;OUT=Path('/Users/zxwang/repos/PingTi-Arm/fusion/mobile_picker')
res={}
try:
 # Copy an existing appearance rather than downloading a material library.
 base=des.appearances.item(0)
 palette={}
 for key,rgb in [('silver',(175,185,198)),('blue',(35,106,170)),('orange',(231,145,38)),('steel',(72,77,86))]:
  a=des.appearances.itemByName('Picker_'+key)
  if not a:a=des.appearances.addByCopy(base,'Picker_'+key)
  for pp in a.appearanceProperties:
   if isinstance(pp,adsk.core.ColorProperty):
    try:pp.value=adsk.core.Color.create(*rgb,255)
    except:pass
  palette[key]=a
 for o in root.allOccurrences:
  name=o.fullPathName;top=name.split('+')[0]
  if top.startswith(('02_','04_','05_','07_','08_')):
   key='silver'
   if top.startswith(('04_','05_')) or 'L型压脚' in name or '机械臂底座压板' in name:key='blue'
   if '仿形定位座' in o.name or '定位销' in o.name:key='orange'
   if top.startswith('08_') and '定位销' not in o.name:key='steel'
   for b in o.component.bRepBodies:b.appearance=palette[key]
  try:o.component.isJointsFolderLightBulbOn=False
  except:pass
 root.isJointsFolderLightBulbOn=False
 des.activateRootComponent()
 v=app.activeViewport;v.visualStyle=adsk.core.VisualStyles.ShadedWithVisibleEdgesOnlyVisualStyle
 cam=v.camera;cam.viewOrientation=adsk.core.ViewOrientations.IsoTopRightViewOrientation;cam.isFitView=True;v.camera=cam;v.refresh()
 res['overview_png']=v.saveAsImageFile(str(OUT/'assembly_overview.png'),1600,1400)
 app.activeDocument.save('接口方案A：完成原生实体总装与接口检查；待厂家端盖承载与整机稳定性验证')
 ex=des.exportManager
 res['f3d']=ex.execute(ex.createFusionArchiveExportOptions(str(OUT/'Mobile_Picker_Assembly_A.f3d')))
 try:res['step']=ex.execute(ex.createSTEPExportOptions(str(OUT/'Mobile_Picker_Assembly_A.step')))
 except:res['step_error']=traceback.format_exc()
 res['fusion_web_url']=app.activeDocument.dataFile.fusionWebURL
 res['datafile_id']=app.activeDocument.dataFile.id
 res['local_saved_version']=app.activeDocument.dataFile.versionNumber
 print(json.dumps(res,ensure_ascii=False,indent=2))
except:res['error']=traceback.format_exc();print(res['error'])
(OUT/'export_results.json').write_text(json.dumps(res,ensure_ascii=False,indent=2),encoding='utf-8')
