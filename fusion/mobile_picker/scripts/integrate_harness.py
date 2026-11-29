exec(open('/Users/zxwang/repos/PingTi-Arm/fusion/mobile_picker/scripts/integration_common.py',encoding='utf-8').read())
R=50.;CHAIN_L=760.;FZ=530.;MZ=620.;X=135.
def chain_point(s,h):
 zb=(FZ+MZ+h+math.pi*R-CHAIN_L)/2;l1=FZ-zb;arc=math.pi*R
 if s<=l1:return (X,-R,FZ-s),(0,0,-1)
 if s<l1+arc:
  a=(s-l1)/R;return (X,-R*math.cos(a),zb-R*math.sin(a)),(0,math.sin(a),-math.cos(a))
 return (X,R,zb+s-l1-arc),(0,0,1)
def chain_geometry(parent,h):
 group=component(parent,'拖链_内30x20_R50_L760_h'+str(h),'chain');c=group.component;bf=c.features.baseFeatures.add();bf.startEdit();bodies=[]
 for i in range(38):
  p,t=chain_point((i+.5)*20,h);center=point(*p);axis=vector(*t);width=vector(1,0,0)
  outer=tm.createBox(adsk.core.OrientedBoundingBox3D.create(center,axis,width,1.92,4.,2.6));inner=tm.createBox(adsk.core.OrientedBoundingBox3D.create(center,axis,width,2.1,3.,2.));cut(outer,inner);bodies.append(c.bRepBodies.add(outer,bf))
 bf.finishEdit()
 for i,b in enumerate(bodies):b.name='链节_'+str(i+1);b.appearance=color('black')
 return group

def wire(parent,name,points,r,col,role='cable'):
 g=component(parent,name,role);c=g.component;bf=c.features.baseFeatures.add();bf.startEdit();bodies=[]
 for a,b in zip(points,points[1:]):
  if sum((a[i]-b[i])**2 for i in range(3))<1e-8:continue
  bodies.append(c.bRepBodies.add(cylinder(a,b,r),bf))
 # Joint spheres give a continuous visual envelope at routing bends; not a cable bend validation.
 for p in points[1:-1]:bodies.append(c.bRepBodies.add(tm.createSphere(point(*p),r/10),bf))
 bf.finishEdit()
 for b in bodies:b.name=name;b.appearance=color(col)
 return g

def chain_wire_points(h,dx):
 zb=(FZ+MZ+h+math.pi*R-CHAIN_L)/2
 ps=[(X+dx,-R,FZ),(X+dx,-R,zb)]
 for i in range(1,19):
  a=math.pi*i/18;ps.append((X+dx,-R*math.cos(a),zb-R*math.sin(a)))
 ps.append((X+dx,R,MZ+h));return ps

def path_length(ps):return sum(math.sqrt(sum((a[i]-b[i])**2 for i in range(3))) for a,b in zip(ps,ps[1:]))
try:
 if stage_done('harness_v1'):raise RuntimeError('Harness already complete')
 lower=next(o for o in root.occurrences if o.name.startswith('04_'));cradle=next(o for o in root.occurrences if o.name.startswith('07_'));hw=next(o for o in root.occurrences if o.name.startswith('08_'))
 # Reuse two right-hand lower-plate clamp holes and one upper-carrier hole.
 for o in list(hw.component.occurrences):
  if o.name.startswith(('下板M5x','仿形座M6x12')):
   bb=bounds(o);x=(bb[0][0]+bb[1][0])/2;y=(bb[0][1]+bb[1][1])/2
   if (o.name.startswith('下板M5x') and abs(x-80)<.1 and abs(abs(y)-40)<.1) or (o.name.startswith('仿形座M6x12') and abs(x-70)<.1 and abs(y-50)<.1):o.deleteMe()
 harness=component(root,'14_升降300mm线束_拖链R50_L760_两姿态','layout');hc=harness.component;fixed=component(hc,'固定支撑与底盘走线','fixed');fc=fixed.component
 foot=box(70,-62,218,113,62,220);union(foot,box(110,-60,219.9,113,-40,246));drill(foot,[(80,-40),(80,40)],217,222,2.75)
 for z in [230,242]:cut(foot,cylinder((109,-50,z),(114,-50,z),2.75))
 add(fc,'拖链固定导向立杆_L支架',foot,'blue','structure')
 for y in [-40,40]:
  add(fc,'导向架M5垫片',ring((80,y,220),(80,y,221),9,5.4),'silver','fastener');screw(fc,'导向架M5x16_替换下板两螺钉',(80,y,205),(80,y,221),5,5)
 guide=extrusion_z(100,-50,220,320);add(fc,'2020拖链导向立杆_L320',guide,'silver','structure')
 for z in [230,242]:
  add(fc,'导向立杆M5垫片',ring((113,-50,z),(114.5,-50,z),9,5.4),'silver','fastener');screw(fc,'导向立杆M5x10',(104.5,-50,z),(114.5,-50,z),5,5)
 fixed_end=box(110,-62,528,156,-38,532)
 for dx,r,col,name in [(-10,2.5,'cyan','腕部相机USB'),(-3,2.5,'green','Top相机USB'),(4,2.5,'blue','机械臂USB'),(11,3.5,'red','机械臂供电')]:cut(fixed_end,zc(X+dx,-50,527,533,r+.4))
 add(fc,'拖链固定端_过线与夹持板',fixed_end,'blue','chain_anchor')
 for z in [535]:screw(fc,'固定端连接M5x10',(104.5,-50,z),(114.5,-50,z),5,5)
 cables=[(-10,2.5,'cyan','腕部相机USB'),(-3,2.5,'green','Top相机USB'),(4,2.5,'blue','机械臂USB'),(11,3.5,'red','机械臂12V供电')]
 length_report=[]
 for dx,r,col,name in cables:
  ps=[(50,145+dx,255),(95,145+dx,255),(120+dx,80,260),(X+dx,-50,310),(X+dx,-50,FZ)]
  wire(fc,name+'_固定段',ps,r,col);length_report.append({'name':name,'fixed_route_mm':path_length(ps),'chain_analytical_mm':CHAIN_L})
 wire(fc,'辅助电池至电源分配_固定路径示意',[(-100,-190,275),(-120,-190,250),(-155,-90,230),(-155,90,220),(-50,110,215)],3.5,'red')
 wire(fc,'控制器供电及485_固定路径示意',[(-50,115,220),(-110,90,230),(-120,82,250),(-120,75,270)],2.5,'purple')
 wire(fc,'底盘USB_固定路径示意',[(50,160,255),(95,160,255),(115,195,220),(120,212,200)],2.5,'blue')
 # Moving end bracket is built once per endpoint, not as extra installed hardware.
 states=[]
 for h in [0,300]:
  state=component(hc,'收回_h0_线束' if h==0 else '升起_h300_线束_检查参考','layout');sc=state.component;states.append(state)
  bracket=box(60,38,644+h,103,62,647+h);union(bracket,box(100,38,621+h,103,62,644.1+h));union(bracket,box(100,38,618+h,156,62,621.1+h));drill(bracket,[(70,50)],643+h,648+h,3.3)
  for dx,r,col,name in cables:cut(bracket,zc(X+dx,50,617+h,622+h,r+.4))
  add(sc,'拖链移动端L支架_复用M6孔',bracket,'blue','chain_anchor');add(sc,'移动端M6垫片',ring((70,50,647+h),(70,50,648+h),12,6.6),'silver','fastener');screw(sc,'移动端M6x20_替换载台螺钉',(70,50,628+h),(70,50,648+h),6,6)
  chain_geometry(sc,h)
  for idx,(dx,r,col,name) in enumerate(cables):
   wire(sc,name+'_拖链活动段',chain_wire_points(h,dx),r,col)
   if idx==0:
    ps=[(X+dx,50,MZ),(115,70,660),(70,75,730),(65,65,820),(65,65,955),(70,85,995),(70,150,1015),(70,320,1015),(55,360,1030),(50,400,1040),(45,435,1060),(-6,414,1078)]
   elif idx==1:ps=[(X+dx,50,MZ),(115,70,660),(115,-30,710),(28,-65,740),(28,-65,1110),(28,-55,1165),(18,-30,1180)]
   elif idx==2:ps=[(X+dx,50,MZ),(115,70,660),(90,80,680),(-70,80,680),(-70,50,680)]
   else:ps=[(X+dx,50,MZ),(115,75,650),(80,75,680),(65,50,680)]
   ps=[(x,y,z+h) for x,y,z in ps];wire(sc,name+'_上部路径与关节余量_示意',ps,r,col)
   if h==0:length_report[idx]['upper_route_mm']=path_length(ps);length_report[idx]['total_route_mm']=length_report[idx]['fixed_route_mm']+CHAIN_L+path_length(ps)
  state.isLightBulbOn=(h==0)
 # Keep fixed support tied to the fixed lower adapter; flexible geometry is a layout representation.
 lock_children(fixed);rigid(root,harness,lower,'线束布局参考—固定底架')
 heights=[]
 for h in [0,50,100,150,200,250,300]:
  zb=(FZ+MZ+h+math.pi*R-CHAIN_L)/2;heights.append({'lift_mm':h,'fixed_leg_mm':FZ-zb,'moving_leg_mm':MZ+h-zb,'bend_radius_mm':R,'bottom_centerline_z_mm':zb-R,'analytical_length_mm':FZ+MZ+h-2*zb+math.pi*R})
 save_json('harness_layout.json',{'stroke_mm':300,'chain':{'length_mm':CHAIN_L,'nominal_pitch_mm':20,'links':38,'bend_radius_mm':R,'inner_width_height_mm':[30,20],'outer_width_height_mm':[40,26],'fixed_end_mm':[X,-R,FZ],'moving_end_retracted_mm':[X,R,MZ],'moving_end_extended_mm':[X,R,MZ+300],'selection':'Generic drag-chain geometry; vendor model and continuous-flex cable ratings not yet selected'},'height_samples':heights,'cable_routes':length_report,'suggested_purchased_lengths_m':{'wrist_camera_usb':3,'top_camera_usb':3,'arm_usb':2,'arm_power':2},'scope':'Exact constant-length nominal chain centerline at endpoints and intermediate heights; upper arm cable path/connector termination is a schematic and not a full arm-motion flex validation','wrist_roll':'USB tether cannot support unlimited repeated wrist rotation; physical twist allowance and software limits must be set before use'})
 finish_stage('harness_v1')
except:
 note(traceback.format_exc());save_json('harness_error.json',{'error':traceback.format_exc()})
