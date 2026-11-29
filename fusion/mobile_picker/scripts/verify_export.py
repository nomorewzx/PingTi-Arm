import adsk.core, adsk.fusion, json, traceback, math
from pathlib import Path
app=adsk.core.Application.get();d=adsk.fusion.Design.cast(app.activeProduct);r=d.rootComponent;OUT=Path('/Users/zxwang/repos/PingTi-Arm/fusion/mobile_picker')
def xyz(p):return [round(v*10,4) for v in (p.x,p.y,p.z)]
report={}
try:
 report['document']=app.activeDocument.name
 report['datafile_id']=app.activeDocument.dataFile.id
 report['top_components']=[o.name for o in r.occurrences]
 report['assembly_rigid_joints']=r.asBuiltJoints.count
 report['components']=r.allOccurrences.count
 report['native_solid_bodies']=sum(o.bRepBodies.count for o in r.allOccurrences)
 report['arm_asbuilt_joints']=next(o.component.asBuiltJoints.count for o in r.occurrences if o.name.startswith('06_'))
 report['bounds_mm']=[xyz(r.boundingBox.minPoint),xyz(r.boundingBox.maxPoint)]
 report['feature_issues']=[]
 for o in r.allOccurrences:
  for f in o.component.features:
   if f.healthState!=adsk.fusion.FeatureHealthStates.HealthyFeatureHealthState:
    report['feature_issues'].append({'component':o.fullPathName,'feature':f.name,'message':f.errorOrWarningMessage})
 # Structural interfaces, source mating bodies only; exclude threaded hardware envelopes.
 structural=[];mating=[]
 for o in r.allOccurrences:
  top=o.fullPathName.split('+')[0]
  for b in o.bRepBodies:
   if not b.isVisible or b.name.startswith('保护垫'):continue
   item=(o.fullPathName+'/'+b.name,top,b)
   if top.startswith(('02_','04_','05_','07_')):structural.append(item)
   elif (top.startswith('01_') and '上装模型' in o.fullPathName) or (top.startswith('03_') and any(n in o.fullPathName for n in ['JC35TM3-IT','JC35TM3-MT','JC35TM3-0T','JC35TN3-3G-FP','00_6:'])) or (top.startswith('06_') and 'base_link' in o.fullPathName):mating.append(item)
 report['interference_scope']={'structural_bodies':len(structural),'source_mating_bodies':len(mating),'excluded':'简化紧固件螺纹包络、柔性保护垫的预期贴合面、源部件内部已有干涉、全行程运动包络','method':'Native temporary BRep pairwise intersections after bounding-box filter'}
 report['interface_interferences']=[];report['intersection_errors']=[];report['intersection_pairs_checked']=0
 tm=adsk.fusion.TemporaryBRepManager.get()
 allb=structural+mating
 for ia,a in enumerate(allb):
  if ia>=len(structural):break
  for b in allb[ia+1:]:
   ba,bb=a[2].boundingBox,b[2].boundingBox
   overlap=[min(getattr(ba.maxPoint,k),getattr(bb.maxPoint,k))-max(getattr(ba.minPoint,k),getattr(bb.minPoint,k)) for k in ['x','y','z']]
   if min(overlap)<0.00001:continue
   report['intersection_pairs_checked']+=1
   try:
    ta,tb=tm.copy(a[2]),tm.copy(b[2])
    ok=tm.booleanOperation(ta,tb,adsk.fusion.BooleanTypes.IntersectionBooleanType)
    if not ok:
     report['intersection_errors'].append([a[0],b[0],'kernel returned False']);continue
    vol=ta.volume*1000 if ta.isValid else 0
    if vol>0.01:report['interface_interferences'].append({'a':a[0],'b':b[0],'volume_mm3':round(vol,5)})
   except Exception as ex:report['intersection_errors'].append([a[0],b[0],str(ex)])
 # Check the changed screw envelopes against 2020 solids; threaded T-nut contacts are outside this check.
 rails=[o for o in r.allOccurrences if o.fullPathName.startswith('02_') and o.name.startswith('2020')]
 fasts=[o for o in r.allOccurrences if o.fullPathName.startswith('08_') and o.name.startswith(('下板M5x10_加1mm垫片','角片M5x10','压脚侧面M5x10'))]
 report['t_slot_fastener_check']={'fasteners':len(fasts),'rails':len(rails),'interferences':[],'errors':[],'measured_axial_clearances_mm':[]}
 for fo in fasts:
  fb=fo.bRepBodies.item(0);q=fb.boundingBox
  if fo.name.startswith('压脚侧面'):
   tip=min(abs(q.minPoint.x),abs(q.maxPoint.x))*10
   gap=tip-84.2
  else:
   tip=q.minPoint.z*10;gap=tip-204.2
  report['t_slot_fastener_check']['measured_axial_clearances_mm'].append({'name':fo.name,'clearance':round(gap,4)})
  for ro in rails:
   rb=ro.bRepBodies.item(0);z=rb.boundingBox
   overlap=[min(getattr(q.maxPoint,k),getattr(z.maxPoint,k))-max(getattr(q.minPoint,k),getattr(z.minPoint,k)) for k in ['x','y','z']]
   if min(overlap)<0.00001:continue
   try:
    temp=tm.copy(fb);ok=tm.booleanOperation(temp,tm.copy(rb),adsk.fusion.BooleanTypes.IntersectionBooleanType)
    if not ok:raise RuntimeError('Kernel returned False')
    vol=temp.volume*1000 if temp.isValid else 0
    if vol>0.01:report['t_slot_fastener_check']['interferences'].append({'fastener':fo.fullPathName,'rail':ro.fullPathName,'volume_mm3':round(vol,5)})
   except Exception as ex:report['t_slot_fastener_check']['errors'].append(str(ex))
 assert len(fasts)==20,'Expected 20 refined T-slot screws'
 assert not report['t_slot_fastener_check']['interferences'] and not report['t_slot_fastener_check']['errors'],'Refined screw / rail clearance check failed'
 report['status']='verified_geometry' if not report['interface_interferences'] and not report['intersection_errors'] else 'needs_geometry_correction'
 (OUT/'verification.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8')
 print('Verification status: '+report['status'])
except:
 report['error']=traceback.format_exc();(OUT/'verification.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8');print(traceback.format_exc())
