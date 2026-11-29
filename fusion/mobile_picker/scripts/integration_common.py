import adsk.core,adsk.fusion,json,math,traceback
from pathlib import Path
app=adsk.core.Application.get();des=adsk.fusion.Design.cast(app.activeProduct);root=des.rootComponent;tm=adsk.fusion.TemporaryBRepManager.get()
OUT=Path('/Users/zxwang/repos/PingTi-Arm/fusion/mobile_picker/integration');EXP=OUT/'exports';EXP.mkdir(exist_ok=True)
def point(x,y,z):return adsk.core.Point3D.create(x/10,y/10,z/10)
def vector(x,y,z):return adsk.core.Vector3D.create(x,y,z)
def box(x0,y0,z0,x1,y1,z1):
 return tm.createBox(adsk.core.OrientedBoundingBox3D.create(point((x0+x1)/2,(y0+y1)/2,(z0+z1)/2),vector(1,0,0),vector(0,1,0),(x1-x0)/10,(y1-y0)/10,(z1-z0)/10))
def cylinder(a,b,r):return tm.createCylinderOrCone(point(*a),r/10,point(*b),r/10)
def zc(x,y,z0,z1,r):return cylinder((x,y,z0),(x,y,z1),r)
def boolean(a,b,kind):
 assert tm.booleanOperation(a,b,kind),'Boolean failed';return a
def cut(a,b):return boolean(a,b,adsk.fusion.BooleanTypes.DifferenceBooleanType)
def union(a,b):return boolean(a,b,adsk.fusion.BooleanTypes.UnionBooleanType)
def moved(body,t):
 q=tm.copy(body);assert tm.transform(q,t);return q
def translated(body,x=0,y=0,z=0):
 t=adsk.core.Matrix3D.create();t.translation=vector(x/10,y/10,z/10);return moved(body,t)
def bounds(b):
 q=b.boundingBox;return [[p.x*10,p.y*10,p.z*10] for p in [q.minPoint,q.maxPoint]]
def overlaps(a,b):
 aa,bb=bounds(a),bounds(b);return all(aa[0][i]<bb[1][i] and aa[1][i]>bb[0][i] for i in range(3))
def intersection_volume(a,b):
 if not overlaps(a,b):return 0.
 q=tm.copy(a);assert tm.booleanOperation(q,b,adsk.fusion.BooleanTypes.IntersectionBooleanType);return q.volume*1000
COLORS={'cyan':(35,158,188),'green':(41,134,75),'silver':(177,188,198),'black':(40,47,58),'orange':(232,146,43),'purple':(156,95,185),'red':(210,58,49),'yellow':(239,198,52),'blue':(45,104,181)}
def color(name):
 tag='Integration_'+name;a=des.appearances.itemByName(tag)
 if not a:
  a=des.appearances.addByCopy(des.appearances.item(0),tag)
  for p in a.appearanceProperties:
   if isinstance(p,adsk.core.ColorProperty):
    try:p.value=adsk.core.Color.create(*COLORS[name],255)
    except:pass
 return a
def component(parent,name,role='fixed',transform=None):
 o=parent.occurrences.addNewComponent(transform or adsk.core.Matrix3D.create());o.component.name=name;o.component.attributes.add('PickerIntegration','role',role);return o
def add(parent,name,body,col='silver',role='structure',spec=''):
 o=component(parent,name,role);c=o.component;bf=c.features.baseFeatures.add();bf.name=name;bf.startEdit();b=c.bRepBodies.add(body,bf);bf.finishEdit();b.name=name;b.appearance=color(col)
 if spec:c.attributes.add('PickerIntegration','spec',spec)
 return o

def ring(a,b,od,id):return cut(cylinder(a,b,od/2),cylinder(a,b,id/2))
def drill(body,centers,z0,z1,r):
 for x,y in centers:cut(body,zc(x,y,z0,z1,r))
 return body

def bar(a,b,width,height):
 pa,pb=point(*a),point(*b);axis=pa.vectorTo(pb);length=axis.length;axis.normalize()
 w=vector(1,0,0)
 if abs(axis.dotProduct(w))>.95:w=vector(0,1,0)
 h=axis.crossProduct(w);h.normalize();w=h.crossProduct(axis);w.normalize()
 return tm.createBox(adsk.core.OrientedBoundingBox3D.create(point(*[(a[i]+b[i])/2 for i in range(3)]),axis,w,length,width/10,height/10))
def extrusion_z(x,y,z0,L):
 q=box(x-10,y-10,z0,x+10,y+10,z0+L)
 cut(q,zc(x,y,z0-1,z0+L+1,2.1))
 for angle in [0,math.pi/2,math.pi,math.pi*1.5]:
  t=adsk.core.Matrix3D.create();t.setToRotation(angle,vector(0,0,1),point(x,y,0))
  for b in [box(x-3,y+8.2,z0-1,x+3,y+11,z0+L+1),box(x-5,y+4.2,z0-1,x+5,y+8.21,z0+L+1)]:cut(q,moved(b,t))
 return q

def screw(parent,name,a,b,d=5,head=4,col='black'):
 # b = bearing surface, a = threaded tip; simplified thread envelope.
 q=cylinder(a,b,d/2);v=[b[i]-a[i] for i in range(3)];n=math.sqrt(sum(x*x for x in v));end=tuple(b[i]+v[i]/n*head for i in range(3));union(q,cylinder(b,end,d*.85));return add(parent,name,q,col,'fastener','螺纹简化包络；与啮合材料的预期重叠不作为干涉')
def rigid(comp,a,b,name):
 i=comp.asBuiltJoints.createInput(a,b,None);i.setAsRigidJointMotion();j=comp.asBuiltJoints.add(i);j.name=name;return j

def lock_children(o):
 ch=adsk.core.ObjectCollection.create()
 for x in o.component.occurrences:ch.add(x)
 if ch.count>1:o.component.rigidGroups.add(ch,False)
def save_json(name,data):(OUT/name).write_text(json.dumps(data,ensure_ascii=False,indent=2),encoding='utf-8')
def note(message):
 with (OUT/'integration_build.log').open('a',encoding='utf-8') as f:f.write(message+'\n')
 print(message)
def finish_stage(name):root.attributes.add('PickerIntegration',name,'complete');note(name+'_COMPLETE')
def stage_done(name):return root.attributes.itemByName('PickerIntegration',name) is not None
assert app.activeDocument.dataFile and app.activeDocument.dataFile.name=='Mobile_Picker_Assembly_A_20261028','Activate target assembly first'
