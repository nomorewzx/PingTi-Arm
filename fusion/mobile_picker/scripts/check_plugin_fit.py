"""Read-only BRep fit study in the gripper's local frame. Does not modify assembly."""
import adsk.core,adsk.fusion,json,traceback,math
from pathlib import Path
app=adsk.core.Application.get();out=Path('/Users/zxwang/repos/PingTi-Arm/fusion/mobile_picker/integration');tm=adsk.fusion.TemporaryBRepManager.get()
def bb(b):
 q=b.boundingBox;return [[p.x*10,p.y*10,p.z*10] for p in [q.minPoint,q.maxPoint]]
def overlap(a,b):
 aa=bb(a);bbx=bb(b);return all(aa[0][i]<bbx[1][i] and aa[1][i]>bbx[0][i] for i in range(3))
res={'cad_modified':False,'scope':'Current arm pose, native printed parts/servos only; camera board, screws, cables and full motion are excluded','body_tests':[]}
try:
 assembly=app.activeDocument;design=adsk.fusion.Design.cast(app.activeProduct);root=design.rootComponent
 assert assembly.dataFile.name=='Mobile_Picker_Assembly_A_20261028'
 grip=next(o for o in root.allOccurrences if o.name=='gripper_mount:1');inv=grip.transform2.copy();inv.invert()
 # The 14.8 mm boss enters the existing 15 mm side bore, normal +X in gripper local coordinates.
 # Local plug Z -> gripper +X; plug Y -> gripper -Y; plug X -> gripper +Z.
 transform=adsk.core.Matrix3D.create();transform.setWithArray([0,0,1,-3.52,0,-1,0,.1060188298624651,1,0,0,2.251502326993718,0,0,0,1])
 opts=app.importManager.createSTEPImportOptions('/Users/zxwang/repos/SO-ARM100/Optional/Wrist_Cam_Plug_Mount_32x32_UVC_Module/stl/SO-ARM100 Plug camera.step')
 tempdoc=app.importManager.importToNewDocument(opts);td=adsk.fusion.Design.cast(app.activeProduct);tr=td.rootComponent
 imported=list(tr.bRepBodies)
 for o in tr.allOccurrences:imported.extend(o.bRepBodies)
 assert len(imported)==1
 raw=tm.copy(imported[0]);plug=tm.copy(raw);tm.transform(plug,transform)
 # Copy the original local arm geometry before closing the temporary document.
 local_parts=[]
 for o in root.allOccurrences:
  if not o.fullPathName.startswith('06_'):continue
  for b in o.component.bRepBodies:
   tb=tm.copy(b);tm.transform(tb,o.transform2);tm.transform(tb,inv)
   if not overlap(plug,tb):continue
   local_parts.append((o.name,tb))
 tempdoc.close(False);assembly.activate()
 for name,b in local_parts:
  intersection=tm.copy(plug)
  ok=tm.booleanOperation(intersection,b,adsk.fusion.BooleanTypes.IntersectionBooleanType)
  volume=intersection.volume*1000 if ok else None
  res['body_tests'].append({'part':name,'boolean_ok':ok,'intersection_mm3':volume,'is_penetration':volume is not None and volume>.01})
 res['transform_gripper_from_plug_cm']=list(transform.asArray());res['plug_bbox_in_gripper_mm']=bb(plug)
 res['nominal_plug_diameter_mm']=14.8;res['gripper_bore_diameter_mm']=15.;res['nominal_radial_clearance_mm']=.1;res['plug_boss_length_mm']=8.
 res['assembly_fastener_hole_pitch_in_plug_mm']=[19.09634402407374,25.3606099630487]
 res['mounting_fasteners_verified']=False
 res['mounting_note']='Existing side bore supports locating; four retention screw locations must be checked against the original printed body. Do not assume tool-free retention or existing pilot holes.'
 res['penetrating_pairs']=[x for x in res['body_tests'] if x['is_penetration']]
 res['boolean_errors']=[x for x in res['body_tests'] if not x['boolean_ok']]
 (out/'plugin_fit_check.json').write_text(json.dumps(res,ensure_ascii=False,indent=2),encoding='utf-8')
 print('PLUGIN_FIT_CHECK_OK '+str(len(res['body_tests']))+' bodies; '+str(len(res['penetrating_pairs']))+' penetrating; '+str(len(res['boolean_errors']))+' errors')
except:
 res['error']=traceback.format_exc();(out/'plugin_fit_check.json').write_text(json.dumps(res,ensure_ascii=False,indent=2),encoding='utf-8');print(res['error'])
