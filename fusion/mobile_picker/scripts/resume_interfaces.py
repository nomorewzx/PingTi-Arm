import adsk.core, adsk.fusion, math, json, traceback
from pathlib import Path
app=adsk.core.Application.get(); des=adsk.fusion.Design.cast(app.activeProduct); root=des.rootComponent
OUT=Path('/Users/zxwang/repos/PingTi-Arm/fusion/mobile_picker');tm=adsk.fusion.TemporaryBRepManager.get();log=[];bom=[]
def note(s):
 log.append(s);(OUT/'build_log.json').write_text(json.dumps(log,ensure_ascii=False,indent=2));print(s)
def p(x,y,z):return adsk.core.Point3D.create(x/10,y/10,z/10)
def box(x0,y0,z0,x1,y1,z1):
 return tm.createBox(adsk.core.OrientedBoundingBox3D.create(p((x0+x1)/2,(y0+y1)/2,(z0+z1)/2),adsk.core.Vector3D.create(1,0,0),adsk.core.Vector3D.create(0,1,0),(x1-x0)/10,(y1-y0)/10,(z1-z0)/10))
def cyl(x,y,z0,z1,r):return tm.createCylinderOrCone(p(x,y,z0),r/10,p(x,y,z1),r/10)
def cyla(a,b,r):return tm.createCylinderOrCone(p(*a),r/10,p(*b),r/10)
def cut(a,b):
 assert tm.booleanOperation(a,b,adsk.fusion.BooleanTypes.DifferenceBooleanType),'cut failed';return a
def join(a,b):
 assert tm.booleanOperation(a,b,adsk.fusion.BooleanTypes.UnionBooleanType),'union failed';return a
def holes(b,points,z0,z1,r):
 for x,y in points:cut(b,cyl(x,y,z0,z1,r))
 return b
def newcomp(name,parent=root):
 o=parent.occurrences.addNewComponent(adsk.core.Matrix3D.create());o.component.name=name;return o
colors={}
def appearance(key,rgb):
 a=des.appearances.addByCopy(des.appearances.item(0),'Picker_'+key)
 for prop in a.appearanceProperties:
  if isinstance(prop,adsk.core.ColorProperty):
   try:prop.value=adsk.core.Color.create(*rgb,255)
   except:pass
 colors[key]=a
 return a
def add(parent,name,b,color='silver',spec=''):
 o=newcomp(name,parent);c=o.component
 bf=c.features.baseFeatures.add();bf.name=name;bf.startEdit();nb=c.bRepBodies.add(b,bf);nb.name=name;bf.finishEdit()
 if color in colors:nb.appearance=colors[color]
 if spec:c.attributes.add('MobilePicker','spec',spec)
 bom.append({'name':name,'spec':spec});return o

def bolt(parent,name,x,y,zseat,length,d,up=True):
 # Unthreaded envelope; shaft length measured from the head bearing surface.
 dr=1 if up else -1;end=zseat+dr*length
 b=cyl(x,y,min(zseat,end),max(zseat,end),d/2)
 hs=zseat-dr*d
 join(b,cyl(x,y,min(hs,zseat),max(hs,zseat),d*.85))
 # socket recess, for identification only
 zz0,zz1=(hs-.1,hs+2) if up else (hs-2,hs+.1)
 cut(b,cyl(x,y,zz0,zz1,d*.3))
 return add(parent,name,b,'steel','简化螺纹包络；实际规格以紧固件BOM为准')
def washer(parent,name,x,y,z0,d,od,h=2):return add(parent,name,cut(cyl(x,y,z0,z0+h,od/2),cyl(x,y,z0-.1,z0+h+.1,d/2+.2)),'steel')

def extrusion_y(cx,cy,cz,L):
 b=box(cx-10,cy-L/2,cz-10,cx+10,cy+L/2,cz+10)
 # Generic 6 mm slot 2020 section, not vendor-specific geometry.
 cut(b,cyla((cx,cy-L/2-1,cz),(cx,cy+L/2+1,cz),2.1))
 for n in range(4):
  a=box(-3,-L/2-1,8.2,3,L/2+1,11)
  q=box(-5,-L/2-1,4.2,5,L/2+1,8.21)
  for t in [a,q]:
   m=adsk.core.Matrix3D.create();m.setToRotation(n*math.pi/2,adsk.core.Vector3D.create(0,1,0),p(0,0,0));m.translation=adsk.core.Vector3D.create(cx/10,cy/10,cz/10);tm.transform(t,m);cut(b,t)
 return b

def rigid(a,b,name):
 i=root.asBuiltJoints.createInput(a,b,None);i.setAsRigidJointMotion();j=root.asBuiltJoints.add(i);j.name=name;return j
try:
 chassis,lift,arm=[root.occurrences.item(i) for i in range(3)]
 frame=next(o for o in root.occurrences if o.name.startswith('02_'));fc=frame.component
 lower=next(o for o in root.occurrences if o.name.startswith('04_'));lc=lower.component
 upper=next(o for o in root.occurrences if o.name.startswith('05_'));uc=upper.component
 cradle=next(o for o in root.occurrences if o.name.startswith('07_'));cc=cradle.component
 hw=next(o for o in root.occurrences if o.name.startswith('08_'));hc=hw.component
 deckpts=[(x,y) for x in [-116,116] for y in [-120,120]]
 # Drill only local chassis snapshot; original document remains unchanged.
 for co in chassis.component.occurrences:
  if co.component.name.startswith('上装模型'):
   for body in list(co.component.bRepBodies):
    temp=tm.copy(body);tm.transform(temp,chassis.transform2)
    for x,y in deckpts:cut(temp,cyl(x,y,184,195,3.3))
    for y in [-120,120]:cut(temp,cyl(102,y,184,195,3))
    inv=chassis.transform2.copy();inv.invert();tm.transform(temp,inv)
    # replace the copied base-feature body in place
    if co.component.features.baseFeatures.count:
     bf=co.component.features.baseFeatures.item(0);bf.startEdit();assert bf.updateBody(bf.bodies.item(0),temp);bf.finishEdit()
    else:
     bn=body.name;body.deleteMe();nb=co.component.bRepBodies.add(temp);nb.name=bn
 note('Local chassis snapshot drilled for 4 M6 clearance holes and 2 datum pins')
 # Base adapter with three datum lips for the column and underside rail locating skirts.
 b=box(-100,-90,210,100,90,218)
 # Four pockets over corner gussets; keep plate bearing on rail tops elsewhere.
 for x in [-80,80]:
  for y in [-70,70]:
   xa,xb=sorted([x,x-math.copysign(30,x)])
   cut(b,box(xa-9.2,y-9.2,209,xb+9.2,y+9.2,214.2))
   holes(b,[(x,y),(x-math.copysign(30,x),y)],209,220,4.6)
 # Through adapter clamping bolts away from corner-plate bolts.
 framebolts=[(x,y) for x in [-80,80] for y in [-40,40]]+[(x,y) for x in [-30,30] for y in [-70,70]]
 holes(b,framebolts,209,219,2.75)
 for x,y in framebolts:
  holes(b,[(x,y)],214,219,4.5)
  bolt(hc,'下板M5x12_T槽固定',x,y,214,12,5,False)
  add(hc,'下板M5_T螺母',holes(box(x-5,y-5,204.3,x+5,y+5,208.1),[(x,y)],204,209,2.1),'steel')
 botpitch=107.3431; bh=[(x*botpitch/2,y*botpitch/2) for x in [-1,1] for y in [-1,1]]
 holes(b,bh,209,219,2.75)
 for x in [-1,1]:
  xa,xb=sorted([x*60.15,x*66.15]);join(b,box(xa,-28,217.9,xb,28,225))
 join(b,box(-28,-66.15,217.9,28,-60.15,225))
 # rail skirts, nested against rail outer sides and a cross rail face
 for x in [-1,1]:
  xa,xb=sorted([x*90.15,x*96.15]);join(b,box(xa,-20,202,xb,20,210.1))
 join(b,box(-20,-86.15,202,20,-80.15,210.1))
 add(lc,'下转接板_三面止口_轨道复装裙边',b,'blue','200x180x8, 6061-T6; 立柱止口单侧0.15; 四角孔距107.3431')
 for x,y in bh:
  washer(hc,'立柱下M5垫片_2mm',x,y,208,5,10)
  bolt(hc,'立柱下M5x35_替换原角部M5x25',x,y,208,35,5,True)
 note('Built lower adapter with mechanical datum lips')
 # Upper adapter, direct on column top plane at 628 mm.
 tp=86.1299; th=[(x*tp/2,y*tp/2) for x in [-1,1] for y in [-1,1]]
 b=box(-80,-70,628,80,70,636);holes(b,th,627,637,2.75)
 carrierpts=[(x,y) for x in [-70,70] for y in [-50,50]]
 holes(b,carrierpts,627,637,2.5) # nominal M6 tap pilot
 holes(b,[(-64,0),(64,0)],631.9,637,3)
 # Cable clip and cable-exit clearance near +Y edge.
 cut(b,box(8,35,627,25,55,632))
 # Three outside datum lips engaging top cap, with 0.15 mm side gap.
 join(b,box(51.15,-20,622,57.15,20,628.1));join(b,box(-57.15,-20,622,-51.15,20,628.1));join(b,box(-20,-57.15,622,20,-51.15,628.1))
 add(uc,'上转接板_直接固定_线缆避让',b,'blue','160x140x8, 6061-T6; 孔距86.1299; 4x M6螺孔; 线缆槽17x20x4')
 for x,y in th:
  washer(hc,'立柱上M5垫片_2mm',x,y,636,5,10)
  bolt(hc,'立柱上M5x35_替换原角部M5x25',x,y,638,35,5,False)
 note('Built upper adapter using measured top cap bolt spacing')
 # Carrier and exact-footprint nest; source geometry enlarged by XY clearance translations.
 b=box(-100,-70,636,100,70,644)
 join(b,box(-59,-49,643.9,59,49,650))
 armBase=next(o for o in arm.component.occurrences if o.name.startswith('base_link'))
 tools=[]
 for sb in armBase.bRepBodies:
  # Proxy source body placed in arm-component context, then parent to world.
  t=tm.copy(sb);tm.transform(t,arm.transform2);tools.append(t)
 for t in tools:
  for dx,dy in [(0,0),(.2,0),(-.2,0),(0,.2),(0,-.2),(.2,.2),(.2,-.2),(-.2,.2),(-.2,-.2)]:
   q=tm.copy(t);m=adsk.core.Matrix3D.create();m.translation=adsk.core.Vector3D.create(dx/10,dy/10,0);tm.transform(q,m);cut(b,q)
 holes(b,th,635,645,5.6) # upper screw head/access relief
 holes(b,carrierpts,635,645,3.3)
 holes(b,carrierpts,640,645,5.5)
 holes(b,[(-64,0)],635,641,3)
 holes(b,[(63.5,0),(64.5,0)],635,641,3.05);cut(b,box(63.5,-3.05,635,64.5,3.05,641))
 holes(b,[(-76,0),(76,0)],635,645,2.5)
 add(cc,'机械臂仿形定位座_0p2间隙',b,'orange','200x140x8底板 +6高仿形挡边; CNC铝或试装打印; 轮廓来自机械臂实际底座')
 for x,y in carrierpts:bolt(hc,'仿形座M6x12_沉台',x,y,640,12,6,False)
 for x in [-64,64]:add(hc,'上接口6x8定位销',cyl(x,0,632,640,3),'orange','一圆一X向浮动长孔；销定位、M6夹紧')
 for s in [-1,1]:
  xa,xb=sorted([s*60,s*84]);b=box(xa,-9,644,xb,9,660)
  holes(b,[(s*76,0)],643,661,3.3)
  add(cc,'压板等高支座_'+str(s),b,'silver','24x18x16；保证压板水平')
  xa,xb=sorted([s*36,s*84]);b=box(xa,-9,660,xb,9,666)
  holes(b,[(s*76,0)],659,667,3.3)
  for t in tools:cut(b,tm.copy(t))
  add(cc,'机械臂底座压板_'+str(s),b,'blue','48x18x6; 与底座肩面贴合；接触面加薄保护垫并实测预紧')
  washer(hc,'压板M6垫片',s*76,0,666,6,12)
  bolt(hc,'压板M6x30',s*76,0,668,30,6,False)
 note('Built conformal arm nest, dual clamps and round-slot datum pair')
 # Fix interface parts as assemblies; preserve arm's original 15 joints.
 for o in [frame,lower,upper,cradle,hw]:
  coll=adsk.core.ObjectCollection.create()
  for child in o.component.occurrences:coll.add(child)
  if coll.count>1:o.component.rigidGroups.add(coll,False)
 rigid(frame,chassis,'底架—底盘_刚性安装')
 rigid(lower,frame,'下转接板—2020_刚性安装')
 rigid(lift,lower,'升降柱—下板_收回姿态锁定')
 rigid(upper,lift,'上板—立柱_刚性安装')
 rigid(cradle,upper,'仿形座—上板_定位销+M6')
 rigid(arm,cradle,'机械臂—仿形座_双压板夹紧')
 rigid(hw,chassis,'安装紧固件_当前姿态')
 for o in root.allOccurrences:
  try:o.component.isConstructionFolderLightBulbOn=False;o.component.isSketchFolderLightBulbOn=False;o.component.isOriginFolderLightBulbOn=False
  except:pass
 (OUT/'parts_list.json').write_text(json.dumps(bom,ensure_ascii=False,indent=2))
 app.activeViewport.fit();app.activeDocument.save('接口方案A：2020底架、背衬、端板转接、仿形定位座、定位销与双压板；待载荷与厂家接口确认')
 note('BUILD_COMPLETE')
except:note(traceback.format_exc())
