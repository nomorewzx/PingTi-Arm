import adsk.core, adsk.fusion, traceback, math, json
from pathlib import Path
app=adsk.core.Application.get(); OUT=Path('/Users/zxwang/repos/PingTi-Arm/fusion/mobile_picker')
log=[]
def note(s):
 log.append(s); (OUT/'setup_log.json').write_text(json.dumps(log,ensure_ascii=False,indent=2)); print(s)
def tf(angle,axis,t):
 m=adsk.core.Matrix3D.create();m.setToRotation(angle,adsk.core.Vector3D.create(*axis),adsk.core.Point3D.create(0,0,0));m.translation=adsk.core.Vector3D.create(*[v/10 for v in t]);return m
try:
 sources={}
 for d in app.documents:
  if d.dataFile:
   for key,n in [('chassis','4WD-plus底盘装配'),('lift','升降立柱-3D模型'),('arm','PingTi_Arm_5DOF_v5')]:
    if d.dataFile.name==n:sources[key]=d.dataFile
 assert len(sources)==3,str(sources)
 doc=app.activeDocument
 if not doc.name.startswith('Mobile_Picker_Assembly_A'):
  doc=app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
  doc.saveAs('Mobile_Picker_Assembly_A_20261028',sources['chassis'].parentFolder,'Preliminary interface assembly','')
 design=adsk.fusion.Design.cast(app.activeProduct);root=design.rootComponent
 for o in list(root.occurrences):o.deleteMe()
 note('Created independent assembly document')
 transforms={'chassis':tf(math.pi/2,(1,0,0),(0,0,50)), 'lift':tf(0,(0,0,1),(-1.7268,1.3816,250)), 'arm':tf(math.pi,(0,0,1),(0,814.28,599.3021))}
 names={'chassis':'01_4WD底盘_源V5_原生实体快照','lift':'03_升降立柱_源V1_收回姿态','arm':'06_PingTi机械臂_源v5'}
 tm=adsk.fusion.TemporaryBRepManager.get()
 for k in ['chassis','lift','arm']:
  if k=='arm':
   try:
    o=root.occurrences.addByInsert(sources[k],transforms[k],False)
    assert o
    o.component.name=names[k]
    note('Inserted arm with native joints='+str(o.component.asBuiltJoints.count))
    continue
   except Exception as ex:
    note('Arm insert failed: '+str(ex));raise
  src=next(d for d in app.documents if d.dataFile and d.dataFile.id==sources[k].id)
  sr=adsk.fusion.Design.cast(src.products.itemByProductType('DesignProductType')).rootComponent
  o=root.occurrences.addNewComponent(transforms[k]);o.component.name=names[k]
  o.component.attributes.add('MobilePicker','source_id',sources[k].id)
  o.component.attributes.add('MobilePicker','source_version',str(sources[k].versionNumber))
  count=0
  for so in sr.allOccurrences:
   if so.bRepBodies.count==0:continue
   if k=='lift' and so.name.startswith('M5-25-0001:'):continue
   ch=o.component.occurrences.addNewComponent(adsk.core.Matrix3D.create())
   try: cn=so.name.encode('latin1').decode('gbk')
   except: cn=so.name
   ch.component.name=cn
   bf=ch.component.features.baseFeatures.add();bf.startEdit()
   for sb in so.bRepBodies:
    tb=tm.copy(sb)
    nb=ch.component.bRepBodies.add(tb,bf);nb.name=sb.name
    try:nb.appearance=sb.appearance
    except:pass
    nb.isLightBulbOn=sb.isLightBulbOn
    count+=1
   bf.finishEdit();ch.isLightBulbOn=so.isLightBulbOn
  note('Copied '+k+' native BRep bodies='+str(count))
 root.occurrences.item(0).isGrounded=True
 # Preserve arm joints; static source geometry for chassis and lift stays at the supplied pose.
 for o in root.occurrences:
  if o.component.name.startswith('06_'):continue
  children=adsk.core.ObjectCollection.create()
  for c in o.component.allOccurrences:children.add(c)
  if children.count>1:
   rg=o.component.rigidGroups.add(children,False);rg.name='源模型内部位置锁定'
 for o in root.allOccurrences:
  try:
   o.component.isConstructionFolderLightBulbOn=False
   o.component.isSketchFolderLightBulbOn=False
   o.component.isOriginFolderLightBulbOn=False
  except:pass
 app.activeViewport.fit(); doc.save('Initial source assembly')
 note('SETUP_COMPLETE')
except:
 note(traceback.format_exc())
