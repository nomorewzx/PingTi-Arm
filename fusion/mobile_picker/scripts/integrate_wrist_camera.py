exec(open('/Users/zxwang/repos/PingTi-Arm/fusion/mobile_picker/scripts/integration_common.py',encoding='utf-8').read())
try:
 if stage_done('wrist_v1'):raise RuntimeError('Wrist stage already complete; do not duplicate')
 arm=next(o for o in root.occurrences if o.name.startswith('06_'));gc=next(o for o in arm.component.occurrences if o.name=='gripper_mount:1')
 groot=next(o for o in root.allOccurrences if o.name=='gripper_mount:1');gworld=groot.transform2;ginv=gworld.copy();ginv.invert()
 placement=adsk.core.Matrix3D.create();placement.setWithArray(json.loads((OUT/'plugin_fit_check.json').read_text(encoding='utf-8'))['transform_gripper_from_plug_cm'])
 doc=app.activeDocument;opts=app.importManager.createSTEPImportOptions('/Users/zxwang/repos/SO-ARM100/Optional/Wrist_Cam_Plug_Mount_32x32_UVC_Module/stl/SO-ARM100 Plug camera.step');tdoc=app.importManager.importToNewDocument(opts);td=adsk.fusion.Design.cast(app.activeProduct);bs=list(td.rootComponent.bRepBodies)
 for o in td.rootComponent.allOccurrences:bs.extend(o.bRepBodies)
 assert len(bs)==1
 plug=moved(bs[0],placement);tdoc.close(False);doc.activate()
 # Four side ears reuse existing 1.5 mm pilot bores normal to local Y.
 for sign in [-1,1]:
  for z in [21.5,34.2]:
   ya,yb=sorted([sign*16.3,sign*19.3]);union(plug,box(-40.15,ya,z-3,-27.2,yb,z+3))
   cut(plug,cylinder((-30.2,sign*15.8,z),(-30.2,sign*20.3,z),1.1))
 # Clear every sampled position of the original gripper joint (-12 to +90 degrees).
 jdata=next(j for j in json.loads((OUT/'current_state.json').read_text(encoding='utf-8'))['joints'] if j['name']=='gripper_moving')
 pivot=point(*jdata['origin_mm']);pivot.transformBy(ginv);axis=vector(*jdata['axis']);axis.transformBy(ginv);axis.normalize()
 jaw=next(o for o in root.allOccurrences if o.name=='moving_gripper:1');jawlocal=moved(moved(jaw.component.bRepBodies.item(0),jaw.transform2),ginv)
 fixed=[]
 for o in root.allOccurrences:
  if o.fullPathName.startswith('06_') and o.name!='moving_gripper:1':
   for b in o.component.bRepBodies:fixed.append((o.name,moved(moved(b,o.transform2),ginv)))
 before=plug.volume*1000;samples=[]
 for deg in range(-12,91,2):
  turn=adsk.core.Matrix3D.create();turn.setToRotation(math.radians(deg),axis,pivot);q=moved(jawlocal,turn)
  if overlaps(plug,q):
   for dx,dy,dz in [(0,0,0),(.5,0,0),(-.5,0,0),(0,.5,0),(0,-.5,0),(0,0,.5),(0,0,-.5)]:
    tool=translated(q,dx,dy,dz)
    if overlaps(plug,tool):cut(plug,tool)
  samples.append((deg,q))
 for name,b in fixed:
  if overlaps(plug,b):
   for dx,dy,dz in [(0,0,0),(.15,0,0),(-.15,0,0),(0,.15,0),(0,-.15,0),(0,0,.15),(0,0,-.15)]:
    cut(plug,translated(b,dx,dy,dz))
 checks=[{'jaw_angle_deg':deg,'intersection_mm3':intersection_volume(plug,q)} for deg,q in samples]
 static=[{'part':name,'intersection_mm3':intersection_volume(plug,b)} for name,b in fixed if overlaps(plug,b)]
 assert max([x['intersection_mm3'] for x in checks+static],default=0)<.01,'Interference remains'
 w=component(arm.component,'09_Plug-in腕部相机_沿用原夹爪','moving',gc.transform2)
 mount=add(w.component,'Plug相机座_PingTi适配_侧耳锁紧_夹爪避让',plug,'cyan','structure','定位柱Ø14.8配原Ø15孔；四侧耳利用原Ø1.5孔，M2自攻固定；按-12至90度每2度检查')
 # Parametric camera envelope in the original STEP camera flange coordinates.
 n=(-.9063077870366502,-.42261826174069905,0);u=(0,0,1);v=(-.42261826174069905,.9063077870366502,0)
 c=(-25.82249867782345,-70.9456600292868,37.83553509544725)
 cm=adsk.core.Matrix3D.create();cm.setWithArray([u[0],v[0],n[0],c[0]/10,u[1],v[1],n[1],c[1]/10,u[2],v[2],n[2],c[2]/10,0,0,0,1])
 def camera_body(b):return moved(moved(b,cm),placement)
 pcb=drill(box(-16,-16,-1.7,16,16,-.1),[(x,y) for x in [-13.5,13.5] for y in [-13.5,13.5]],-2,.2,1.1)
 add(w.component,'腕部UVC相机_32x32_PCB包络',camera_body(pcb),'green','envelope','模组32x32；孔距约27；非厂家实物CAD，镜头/USB接口待核对')
 add(w.component,'腕部镜头_Ø13x14包络',camera_body(zc(0,0,-.1,14,6.5)),'black','envelope')
 for sign in [-1,1]:
  for z in [21.5,34.2]:screw(w.component,'侧耳_M2x8_原孔自攻',(-30.2,sign*12.3,z),(-30.2,sign*20.3,z),2,2)
 for x in [-13.5,13.5]:
  for y in [-13.5,13.5]:
   a=point(x,y,-3);b=point(x,y,5)
   for p in [a,b]:p.transformBy(cm);p.transformBy(placement)
   screw(w.component,'相机M2x8_包络',(a.x*10,a.y*10,a.z*10),(b.x*10,b.y*10,b.z*10),2,2)
 lock_children(w);rigid(arm.component,w,gc,'Plug相机—原夹爪_可拆卸刚性连接')
 # Export the adapted print part in original plug coordinates, with explicit mm STL scaling handled by Fusion.
 corrected=tm.copy(plug);inverse=placement.copy();inverse.invert();tm.transform(corrected,inverse)
 tmp=app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType);tmpdes=adsk.fusion.Design.cast(app.activeProduct);tr=tmpdes.rootComponent;bf=tr.features.baseFeatures.add();bf.startEdit();pb=tr.bRepBodies.add(corrected,bf);bf.finishEdit();pb.name='Wrist_Plug_PingTi_Adapted_v1'
 ex=tmpdes.exportManager;stl=ex.createSTLExportOptions(pb,str(EXP/'Wrist_Plug_PingTi_Adapted_v1.stl'));stl.meshRefinement=adsk.fusion.MeshRefinementSettings.MeshRefinementHigh;assert ex.execute(stl);assert ex.execute(ex.createSTEPExportOptions(str(EXP/'Wrist_Plug_PingTi_Adapted_v1.step')))
 tmp.close(False);doc.activate()
 save_json('wrist_adaptation.json',{'component':w.name,'reuses_original_gripper':True,'pilot_holes':{'diameter_mm':1.5,'axis':'gripper local Y','x_mm':-30.2,'z_mm':[21.5,34.2],'ear_inner_y_abs_mm':16.3,'ear_thickness_mm':3,'screw':'M2x8 self-tapping, trial fit required'},'removed_clearance_volume_mm3':before-plug.volume*1000,'jaw_samples':checks,'static_checks':static,'scope':'Native adapter versus original geometry and full declared jaw range sampled every 2 deg; camera envelope, screws, dynamic cables, whole arm workspace and strength not validated'})
 finish_stage('wrist_v1')
except:
 note(traceback.format_exc());save_json('wrist_error.json',{'error':traceback.format_exc()})
