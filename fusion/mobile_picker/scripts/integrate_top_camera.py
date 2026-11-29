exec(open('/Users/zxwang/repos/PingTi-Arm/fusion/mobile_picker/scripts/integration_common.py',encoding='utf-8').read())
try:
 if stage_done('top_camera_v1'):raise RuntimeError('Top camera already installed')
 cradle=next(o for o in root.occurrences if o.name.startswith('07_'));hw=next(o for o in root.occurrences if o.name.startswith('08_'))
 for o in list(hw.component.occurrences):
  if o.name.startswith('仿形座M6x12'):
   bb=bounds(o);x=(bb[0][0]+bb[1][0])/2;y=(bb[0][1]+bb[1][1])/2
   if abs(y+50)<.1 and abs(abs(x)-70)<.1:o.deleteMe()
 top=component(root,'10_Top相机支架_2020_L500_随升降平台','moving');tc=top.component
 t=adsk.core.Matrix3D.create();t.setWithArray([0,0,1,-9,0,1,0,-8.8,-1,0,0,65.7,0,0,0,1])
 cross=moved(extrusion_z(0,0,0,180),t);add(tc,'2020后横梁_L180',cross,'silver','structure','通用槽6截面；实际采购截面待核对')
 mast=extrusion_z(0,-88,667,500);add(tc,'2020相机立杆_L500',mast,'silver','structure','500mm定长切割；相机视野/振动需实测')
 for x in [-70,70]:
  foot=box(x-15,-101,644,x+15,-43,647);union(foot,box(x-15,-101,646.9,x+15,-98,675));drill(foot,[(x,-50)],643,648,3.3);cut(foot,cylinder((x,-103,657),(x,-97,657),2.75));add(tc,'后横梁L支架_通用包络',foot,'blue','structure','复用载台后侧两个M6孔；支架商品孔位待校对')
  add(tc,'后支架M6垫片',ring((x,-50,647),(x,-50,648),12,6.6),'silver','fastener');screw(tc,'后支架M6x20_替换载台螺钉',(x,-50,628),(x,-50,648),6,6)
  add(tc,'横梁连接M5_1p5垫片',ring((x,-102.5,657),(x,-101,657),9,5.4),'silver','fastener');screw(tc,'横梁连接M5x10',(x,-92.5,657),(x,-102.5,657),5,5)
  add(tc,'横梁背槽M5螺母',cut(box(x-5,-96.1,652,x+5,-92.3,662),cylinder((x,-97,657),(x,-92,657),2.1)),'black','fastener')
 # Two L gussets keep the mast foot supported on the cross rail without occupying the arm base.
 for sign in [-1,1]:
  xa,xb=sorted([sign*10,sign*43]);b=box(xa,-97,667,xb,-79,670)
  va,vb=sorted([sign*10,sign*13]);union(b,box(va,-97,669.9,vb,-79,702))
  union(b,bar((sign*13,-88,693),(sign*36,-88,670),4,16))
  cut(b,zc(sign*30,-88,666,672,2.75));cut(b,cylinder((sign*9,-88,687),(sign*15,-88,687),2.75));add(tc,'立杆加强角码_20系列包络',b,'blue','structure')
  add(tc,'角码底M5薄垫片',ring((sign*30,-88,670),(sign*30,-88,671.5),9,5.4),'silver','fastener');screw(tc,'角码底M5x10',(sign*30,-88,661.5),(sign*30,-88,671.5),5,5)
  add(tc,'角码侧M5薄垫片',ring((sign*13,-88,687),(sign*14.5,-88,687),9,5.4),'silver','fastener');screw(tc,'角码侧M5x10',(sign*4.5,-88,687),(sign*14.5,-88,687),5,5)
 # Printable fixed-angle head, using the original reference's approximate 27 mm mounting pitch and 25 degree tilt.
 a=math.radians(25);n=(0,-math.sin(a),math.cos(a));u=(1,0,0);v=(0,math.cos(a),math.sin(a));center=(0,-32,1172)
 head_tf=adsk.core.Matrix3D.create();head_tf.setWithArray([u[0],v[0],n[0],center[0]/10,u[1],v[1],n[1],center[1]/10,u[2],v[2],n[2],center[2]/10,0,0,0,1])
 plate=drill(box(-22,-22,0,22,22,3),[(x,y) for x in [-13.5,13.5] for y in [-13.5,13.5]],-1,4,1.1);cut(plate,zc(0,0,-1,4,9));head=moved(plate,head_tf)
 union(head,box(-22,-78,1120,22,-66,1169))
 for x in [-20,20]:union(head,bar((x,-70,1150),(x,-32,1174),4,8))
 # Clear the board on the rear side of the flange.
 pcb_local=drill(box(-16,-16,3.15,16,16,4.75),[(x,y) for x in [-13.5,13.5] for y in [-13.5,13.5]],3,5,1.1)
 pcb=moved(pcb_local,head_tf);cut(head,moved(box(-16.4,-16.4,3.05,16.4,16.4,9),head_tf))
 for z in [1130,1155]:cut(head,cylinder((0,-79,z),(0,-65,z),2.75))
 ho=add(tc,'Top相机头_2020转接_打印件_25度',head,'cyan','structure','参考cam_mount_top：孔距27、25度；以2020承担长支撑，仅头部转接件打印')
 for z in [1130,1155]:
  add(tc,'相机头M5_3mm垫片',ring((0,-66,z),(0,-63,z),9,5.4),'silver','fastener');screw(tc,'相机头M5x20',(0,-83,z),(0,-63,z),5,5)
  # Nut is in front slot, adjusted final screw length checked separately.
  add(tc,'相机头M5_T螺母',cut(box(-5,-83.7,z-5,5,-79.9,z+5),cylinder((0,-85,z),(0,-79,z),2.1)),'black','fastener')
 add(tc,'Top_UVC相机_32x32_PCB包络',pcb,'green','envelope','镜头/USB实际型号待核对，固定孔约27x27')
 add(tc,'Top镜头_Ø13x14包络',moved(zc(0,0,-14,3,6.5),head_tf),'black','envelope')
 for x in [-13.5,13.5]:
  for y in [-13.5,13.5]:
   p=point(x,y,-3);q=point(x,y,5)
   p.transformBy(head_tf);q.transformBy(head_tf);screw(tc,'Top相机M2x8',(p.x*10,p.y*10,p.z*10),(q.x*10,q.y*10,q.z*10),2,2)
 lock_children(top);rigid(root,top,cradle,'Top相机架—升降载台_刚性安装')
 save_json('top_camera_layout.json',{'mast_length_mm':500,'crossbar_length_mm':180,'head_reference':'SO-ARM100 Optional/Overhead_Cam_Mount_32x32_UVC_Module/stl/cam_mount_top.stl','head_redesigned_for_2020':True,'camera_plate_center_retracted_mm':center,'camera_plate_center_extended_mm':[center[0],center[1],center[2]+300],'camera_optical_axis':[0,math.sin(a),-math.cos(a)],'mounting_pitch_mm':[27,27],'camera_model_scope':'32x32 generic UVC envelope; lens/connector actual model unresolved','field_of_view_validated':False,'support_strength_validated':False})
 finish_stage('top_camera_v1')
except:
 note(traceback.format_exc());save_json('top_camera_error.json',{'error':traceback.format_exc()})
