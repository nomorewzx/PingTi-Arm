exec(open('/Users/zxwang/repos/PingTi-Arm/fusion/mobile_picker/scripts/integration_common.py',encoding='utf-8').read())
try:
 if stage_done('base_equipment_v1'):raise RuntimeError('Base equipment stage already complete')
 frame=next(o for o in root.occurrences if o.name.startswith('02_'));lower=next(o for o in root.occurrences if o.name.startswith('04_'));hw=next(o for o in root.occurrences if o.name.startswith('08_'))
 # Remove only the two original left adapter fasteners reused by the controller tray.
 for o in list(hw.component.occurrences):
  if o.name.startswith('下板M5x'):
   bb=bounds(o)
   cx=(bb[0][0]+bb[1][0])/2;cy=(bb[0][1]+bb[1][1])/2
   if abs(cx+80)<.1 and abs(abs(cy)-40)<.1:o.deleteMe()
 battery=component(root,'12_24V电池_BD-AGV2410_托盘与双绑带','fixed')
 bc=battery.component
 b=box(-125,-216,236,125,-92,239)
 posts=[(x,y) for x in [-80,80] for y in [-140,-110]];drill(b,posts,235,240,2.75)
 for y in [-185,-122]:
  for x in [-104.5,104.5]:cut(b,box(x-1.7,y-14,235,x+1.7,y+14,240))
 # Three-sided low lips; the battery is lifted vertically for removal.
 for x in [-1,1]:
  xa,xb=sorted([x*121,x*125]);union(b,box(xa,-216,239,xb,-92,257))
 union(b,box(-121,-216,239,121,-212,257));union(b,box(-121,-96,239,121,-92,252))
 add(bc,'电池托盘_250x124x3_双绑带槽',b,'silver','structure','平板折弯/角码分体均可；电池包络205x110x95，厂家端子位置待确认')
 for x,y in posts:
  add(bc,'电池托盘金属隔柱_OD10_ID5p4_L26',ring((x,y,210),(x,y,236),10,5.4),'silver')
  add(bc,'托盘_M5滑块螺母_通用槽6包络',cut(box(x-5,y-5,204.4,x+5,y+5,208.1),zc(x,y,204,209,2.1)),'black','fastener')
  add(bc,'托盘M5_1mm垫片',ring((x,y,239),(x,y,240),9,5.4),'silver','fastener')
  screw(bc,'托盘M5x35_槽底余量0p8',(x,y,205),(x,y,240),5,5)
 for y in [-196,-121]:add(bc,'电池减振支承垫_8mm',box(-65,y-6,239,65,y+6,247),'black','soft')
 add(bc,'BD-AGV2410_24V10Ah_205x110x95_厂家包络',box(-102.5,-209,247,102.5,-99,342),'orange','battery','博达BD-AGV2410；205x110x95，厂家标注4kg/15A持续；化学体系、满电电压、端子和供货价格待确认')
 for y in [-185,-122]:
  # 25 mm cam buckle strap envelope, clearance for tightening and padded battery faces.
  strap=box(-105,y-12.5,343,105,y+12.5,344.2)
  union(strap,box(-105,y-12.5,235,-103.8,y+12.5,343.1));union(strap,box(103.8,y-12.5,235,105,y+12.5,343.1));union(strap,box(-104.9,y-12.5,234,104.9,y+12.5,235.2))
  add(bc,'25mm电池绑带_可调长度包络',strap,'black','soft','标准25mm扣具绑带，实物须选额定拉力合适产品')
  add(bc,'绑带扣具_示意',box(105,y-15,310,116,y+15,334),'black','envelope')
  add(bc,'绑带上保护垫',box(-98,y-12.5,342,98,y+12.5,343),'black','soft')
 lock_children(battery);rigid(root,battery,frame,'辅助电池托盘—底架_刚性安装')
 note('BATTERY_TRAY_BUILT')
 # Front removable platform, 4 standard spacers and T-slot fasteners.
 compute=component(root,'11_ROCK5B_Plus安装位_官方孔位_散热与USB预留','fixed');cc=compute.component
 pts=[(x,y) for x in [-80,80] for y in [110,140]]
 boardholes=[(-46.603125,111.479695),(46.546875,111.479695),(-46.621875,160.479695),(46.496875,160.479695)]
 b=box(-95,90,236,95,200,239);drill(b,pts,235,240,2.75);drill(b,boardholes,235,240,1.4)
 # Added ventilation openings between support lines, away from the four mounting holes.
 for x in [-32,-16,0,16,32]:cut(b,box(x-3,123,235,x+3,149,240))
 add(cc,'主控托盘_190x110x3_通风孔',b,'silver','structure','按官方ROCK5B+ V1.2 TOP DXF提取安装孔；对照实物板修订版复核')
 for x,y in pts:
  add(cc,'主控托盘金属隔柱_OD10_ID5p4_L26',ring((x,y,210),(x,y,236),10,5.4),'silver')
  add(cc,'主控托盘M5滑块螺母',cut(box(x-5,y-5,204.4,x+5,y+5,208.1),zc(x,y,204,209,2.1)),'black','fastener')
  add(cc,'主控托盘M5垫片',ring((x,y,239),(x,y,240),9,5.4),'silver','fastener');screw(cc,'主控托盘M5x35',(x,y,205),(x,y,240),5,5)
 for x,y in boardholes:
  add(cc,'ROCK_M2p5金属隔柱_L8',ring((x,y,239),(x,y,247),5,2.7),'silver')
  screw(cc,'ROCK_M2p5安装螺钉',(x,y,240.6),(x,y,248.6),2.5,2)
 pcb=drill(box(-50.096875,107.879695,247,50.096875,182.120305,248.6),boardholes,246,250,1.375)
 add(cc,'ROCK5B_Plus_PCB_官方轮廓及安装孔_简化',pcb,'green','board','官方DXF归一化外廓100.19375x74.24061；4xØ2.75；电子器件与接口为占位示意')
 add(cc,'散热器_45x45x22_选型预留',box(-22.5,122.5,249,22.5,167.5,271),'silver','reservation')
 fan=cut(box(-20,125,271,20,165,281),zc(0,145,270,282,17));add(cc,'40mm风扇_安装包络',fan,'black','reservation')
 # Two guard rails prevent loose cables contacting the board without enclosing its cooling airflow.
 for x in [-61,61]:
  q=box(x-2,100,239,x+2,190,243);union(q,box(x-2,100,242,x+2,104,291));union(q,box(x-2,186,242,x+2,190,291));union(q,box(x-2,100,287,x+2,190,291));add(cc,'主控保护框_示意',q,'blue','structure')
 add(cc,'USB_Hub_100x35x18_选型预留',box(-50,150,199,50,185,217),'blue','reservation','USB连接：底盘、两相机、机械臂控制板、USB485；相机带宽需实测')
 add(cc,'电源转换模块_110x55x28_选型预留',box(-55,92,199,55,147,227),'purple','reservation','预留电池到稳压24V、主控供电和机械臂供电；不是已确认电气接线')
 lock_children(compute);rigid(root,compute,frame,'主控平台—底架_刚性安装')
 note('COMPUTE_TRAY_BUILT')
 control=component(root,'13_升降控制器预留_150x80x45_可拆托盘','fixed');kc=control.component
 tray=box(-150,-85,246,-60,85,249);drill(tray,[(-80,-40),(-80,40)],245,250,2.75)
 for y in [-60,-20,20,60]:cut(tray,box(-143,y-2,245,-118,y+2,250))
 add(kc,'控制器托盘_90x170x3_长槽',tray,'silver','structure')
 for y in [-40,40]:
  add(kc,'控制器金属隔柱_OD10_L28',ring((-80,y,218),(-80,y,246),10,5.4),'silver');add(kc,'控制器托盘M5垫片',ring((-80,y,249),(-80,y,250),9,5.4),'silver','fastener');screw(kc,'控制器托盘M5x45_替换下板两螺钉',(-80,y,205),(-80,y,250),5,5)
 # An outlined volume communicates a reservation rather than a selected controller product.
 for z in [258,303]:
  for y in [-75,75]:add(kc,'控制器预留框_非实物',box(-145,y-1,z-1,-65,y+1,z+1),'purple','reservation')
  for x in [-145,-65]:add(kc,'控制器预留框_非实物',box(x-1,-75,z-1,x+1,75,z+1),'purple','reservation')
 for x in [-145,-65]:
  for y in [-75,75]:add(kc,'控制器预留框_非实物',box(x-1,y-1,258,x+1,y+1,303),'purple','reservation')
 lock_children(control);rigid(root,control,lower,'控制器托盘—下板_刚性安装')
 save_json('base_equipment.json',{'battery':{'model':'BD-AGV2410','source':'https://www.beyonderpower.com/?a=show&id=60','body_bbox_mm':[[-102.5,-209,247],[102.5,-99,342]],'tray_size_mm':[250,124,3],'retention':'2x25mm standard buckle straps + tray stops; upward removal','electrical_fit':'Not yet confirmed; nominal24V label does not mean regulated24V output','capacity_fit':'10Ah reference; actual load/current/duty cycle required'},'rock5bp':{'source':'https://docs.radxa.com/en/rock5/rock5b/download','dxf_file':'ROCK 5B+ _V1.2_TOP.dxf','normalized_mounting_holes_mm':boardholes,'pcb_thickness_assumed_mm':1.6,'spacer_length_mm':8,'model_scope':'Official 2D outline/hole locations with simplified PCB; cooler/fan/interface envelopes are reservations'},'controller_reservation_mm':[150,80,45],'controller_bbox_mm':[[-145,-75,258],[-65,75,303]],'main_power':'Independent chassis supply retained; added battery assumed auxiliary pending user reply'})
 finish_stage('base_equipment_v1')
except:
 note(traceback.format_exc());save_json('base_equipment_error.json',{'error':traceback.format_exc()})
