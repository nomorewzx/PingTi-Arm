exec(open('/Users/zxwang/repos/PingTi-Arm/fusion/mobile_picker/scripts/integration_common.py',encoding='utf-8').read())
try:
 verification=json.loads((OUT/'integration_verification.json').read_text(encoding='utf-8'))
 assert verification['status']=='pass' and not verification['cable_route_diagnostics'],'Finish reported intersections before export'
 # Keep alternative pose geometry out of the exchange file; keep it available in native Fusion.
 for o in root.occurrences:
  if o.name.startswith('15_'):o.isLightBulbOn=False
  if o.name.startswith(('03_','05_','06_','07_','10_')):o.isLightBulbOn=True
  if o.name.startswith('14_'):
   for x in o.component.occurrences:
    if x.name.startswith('收回_h0'):x.isLightBulbOn=True
    if x.name.startswith('升起_h300'):x.isLightBulbOn=False
  if o.name.startswith('08_'):
   for x in o.component.occurrences:
    if bounds(x)[0][2]>600:x.isLightBulbOn=True
 document=app.activeDocument
 document.save('集成总装：Plug-in腕部相机及避让、Top相机架、ROCK5B+安装位、300mm拖链、控制器预留与24V10Ah辅助电池；新增刚性件和走线路径复核通过')
 f3d=EXP/'Mobile_Picker_Integrated_20261102.f3d';ex=des.exportManager;assert ex.execute(ex.createFusionArchiveExportOptions(str(f3d)))
 note('NATIVE_INTEGRATED_F3D_EXPORTED')
 # Exchange-only snapshot: visible geometry at the retracted endpoint, with no hidden alternate-pose duplicates.
 snapshot={};visible_count=0
 for o in root.allOccurrences:
  if not o.isVisible:continue
  top=o.fullPathName.split('+')[0]
  if top.startswith(('15_','16_')) or '升起_h300' in o.fullPathName:continue
  for b in o.component.bRepBodies:
   if not b.isLightBulbOn:continue
   snapshot.setdefault(top,[]).append((moved(b,o.transform2),o.fullPathName+'/'+b.name,b.appearance));visible_count+=1
 tempdoc=app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType);tempdes=adsk.fusion.Design.cast(app.activeProduct);tempdes.designType=adsk.fusion.DesignTypes.DirectDesignType;rr=tempdes.rootComponent
 for name,parts in snapshot.items():
  oo=rr.occurrences.addNewComponent(adsk.core.Matrix3D.create());oo.component.name=name;created=[]
  for q,bname,a in parts:created.append((oo.component.bRepBodies.add(q),bname,a))
  for b,bname,a in created:
   b.name=bname
   try:b.appearance=a
   except:pass
 step=EXP/'Mobile_Picker_Integrated_20261102_retracted.step';assert tempdes.exportManager.execute(tempdes.exportManager.createSTEPExportOptions(str(step)))
 tempdoc.close(False);document.activate()
 info={'fusion_document':document.dataFile.name,'saved_version':document.dataFile.versionNumber,'fusion_web_url':document.dataFile.fusionWebURL,'native_f3d':str(f3d),'retracted_step':str(step),'step_snapshot_visible_bodies':visible_count,'hidden_reference_poses_excluded_from_step':True,'default_pose':'retracted','endpoint_reference':'15_升起300mm终点检查参考_默认隐藏; 14_ group contains h0/h300 chain states','verification':'integration_verification.json','manufacture_ready':False,'remaining':['Controller exact mechanical/electrical model','Battery chemistry/full-charge voltage/current/price and connector confirmation','Actual camera lens, USB plug and video stability','Vendor extrusion, gusset and nut dimensions','Prototype print fit and fastener strength','Whole arm workspace, cable bend/twist endurance and stability/load validation']}
 save_json('integrated_export_results.json',info);note('INTEGRATED_ASSEMBLY_EXPORT_COMPLETE V'+str(info['saved_version']))
except:
 note(traceback.format_exc());save_json('integrated_export_error.json',{'error':traceback.format_exc()})
