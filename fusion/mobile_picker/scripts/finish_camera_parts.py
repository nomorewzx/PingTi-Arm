exec(open('/Users/zxwang/repos/PingTi-Arm/fusion/mobile_picker/scripts/integration_common.py',encoding='utf-8').read())
def replace(o,body,name,col):
 old=list(o.component.bRepBodies);bf=o.component.features.baseFeatures.add();bf.startEdit();b=o.component.bRepBodies.add(body,bf);bf.finishEdit();b.name=name;b.appearance=color(col)
 for q in old:q.deleteMe()
 return b
try:
 arm=next(o for o in root.occurrences if o.name.startswith('06_'));w=next(o for o in arm.component.occurrences if o.name.startswith('09_'));wc=w.component
 placement=adsk.core.Matrix3D.create();placement.setWithArray(json.loads((OUT/'plugin_fit_check.json').read_text(encoding='utf-8'))['transform_gripper_from_plug_cm'])
 n=(-.9063077870366502,-.42261826174069905,0);u=(0,0,1);v=(-.42261826174069905,.9063077870366502,0);c=(-25.82249867782345,-70.9456600292868,37.83553509544725)
 cm=adsk.core.Matrix3D.create();cm.setWithArray([u[0],v[0],n[0],c[0]/10,u[1],v[1],n[1],c[1]/10,u[2],v[2],n[2],c[2]/10,0,0,0,1])
 def cam(b):return moved(moved(b,cm),placement)
 pcb=drill(box(-16,-16,3.6,16,16,5.2),[(x,y) for x in [-13.5,13.5] for y in [-13.5,13.5]],3,6,1.1)
 po=next(o for o in wc.occurrences if o.name.startswith('腕部UVC相机'));lo=next(o for o in wc.occurrences if o.name.startswith('腕部镜头'))
 pcb=cam(pcb);lens=cam(zc(0,0,-11.4,3.6,6.5));replace(po,pcb,'腕部相机PCB_外侧安装_镜头朝夹爪','green');replace(lo,lens,'腕部镜头_朝夹爪工作区','black')
 # Camera flange bodies are envelopes; the lens is passed through the existing opening.
 mount=next(o for o in wc.occurrences if o.name.startswith('Plug相机座'))
 body=tm.copy(mount.component.bRepBodies.item(0));camera_checks=[]
 for name,b in [('pcb',pcb),('lens',lens)]:
  vol=intersection_volume(body,b)
  if vol>.01:
   for dx,dy,dz in [(0,0,0),(.15,0,0),(-.15,0,0),(0,.15,0),(0,-.15,0),(0,0,.15),(0,0,-.15)]:cut(body,translated(b,dx,dy,dz))
  camera_checks.append({'part':name,'before_mm3':vol,'after_mm3':intersection_volume(body,b)})
 replace(mount,body,'Plug相机座_PingTi适配_v1','cyan')
 # Re-export both custom printable camera interfaces with explicit mm units.
 inv=placement.copy();inv.invert();printbody=moved(body,inv)
 top=next(o for o in root.occurrences if o.name.startswith('10_'));head=next(o for o in top.component.occurrences if o.name.startswith('Top相机头_'));headbody=tm.copy(head.component.bRepBodies.item(0))
 headbody=translated(headbody,0,78,-1120)
 document=app.activeDocument;exports=[]
 for name,part in [('Wrist_Plug_PingTi_Adapted_v1',printbody),('Top_Camera_2020_Head_v1',headbody)]:
  td=app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType);dd=adsk.fusion.Design.cast(app.activeProduct);rr=dd.rootComponent;bf=rr.features.baseFeatures.add();bf.startEdit();nb=rr.bRepBodies.add(part,bf);bf.finishEdit();nb.name=name
  ex=dd.exportManager;opts=ex.createSTLExportOptions(nb,str(EXP/(name+'.stl')));opts.unitType=adsk.fusion.DistanceUnits.MillimeterDistanceUnits;opts.sendToPrintUtility=False;opts.meshRefinement=adsk.fusion.MeshRefinementSettings.MeshRefinementHigh
  stl_ok=ex.execute(opts);step_ok=ex.execute(ex.createSTEPExportOptions(str(EXP/(name+'.step'))));exports.append({'name':name,'stl':stl_ok,'step':step_ok,'stl_units':'mm'})
  td.close(False);document.activate()
 save_json('camera_print_exports.json',{'exports':exports,'camera_to_mount_checks':camera_checks,'wrist_camera_optical_direction':'Towards gripper workspace; PCB on outer side of flange, lens passes inward through opening','print_parts_status':'Geometric prototypes; printed fit, fastener strength and vibration/optical calibration require physical validation'})
 finish_stage('camera_parts_v1')
except:
 note(traceback.format_exc());save_json('camera_parts_error.json',{'error':traceback.format_exc()})
