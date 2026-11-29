exec(open('/Users/zxwang/repos/PingTi-Arm/fusion/mobile_picker/scripts/integration_common.py',encoding='utf-8').read())
def replace_world(o,body,col):
 context=next(x for x in root.allOccurrences if x.component.entityToken==o.component.entityToken);inv=context.transform2.copy();inv.invert();q=moved(body,inv)
 while o.component.bRepBodies.count:o.component.bRepBodies.item(0).deleteMe()
 bf=o.component.features.baseFeatures.add();bf.startEdit();o.component.bRepBodies.add(q,bf);bf.finishEdit()
 for b in o.component.bRepBodies:b.appearance=color(col)
def replace_wire_world(o,ps,r,col,parent):
 context=next(x for x in root.allOccurrences if x.component.entityToken==parent.entityToken);inv=context.transform2.copy();inv.invert();name=o.component.name;o.deleteMe()
 new=component(parent,name,'cable');bf=new.component.features.baseFeatures.add();bf.startEdit()
 for a,b in zip(ps,ps[1:]):new.component.bRepBodies.add(moved(cylinder(a,b,r),inv),bf)
 for p in ps[1:-1]:new.component.bRepBodies.add(moved(tm.createSphere(point(*p),r/10),inv),bf)
 bf.finishEdit()
 for b in new.component.bRepBodies:b.appearance=color(col)
 return new

try:
 if stage_done('crossings_v1'):raise RuntimeError('Crossings already refined')
 compute=next(o for o in root.occurrences if o.name.startswith('11_'));cc=compute.component
 points=json.loads((OUT/'base_equipment.json').read_text(encoding='utf-8'))['rock5bp']['normalized_mounting_holes_mm'];stands=[o for o in cc.occurrences if o.name.startswith('ROCK_M2p5金属隔柱')];assert len(stands)==4
 for o,(x,y) in zip(stands,points):replace_world(o,ring((x,y,239),(x,y,247),5,2.05),'silver')
 for o in list(cc.occurrences):
  if o.name.startswith(('ROCK_M2p5上垫片','ROCK_M2p5x6_')):o.deleteMe()
 for x,y in points:
  add(cc,'ROCK_M2p5上垫片',ring((x,y,248.6),(x,y,249.6),5,2.7),'silver','fastener');screw(cc,'ROCK_M2p5x6_上固定',(x,y,243.6),(x,y,249.6),2.5,2);screw(cc,'ROCK_M2p5x6_下固定',(x,y,242),(x,y,236),2.5,2)
 top=next(o for o in root.occurrences if o.name.startswith('10_'));feet=[o for o in top.component.occurrences if o.name.startswith('后横梁L支架_')];assert len(feet)==2
 for o,x in zip(feet,[-70,70]):
  b=box(x-10,-101,644,x+10,-43,647);union(b,box(x-10,-101,646.9,x+10,-98,675));drill(b,[(x,-50)],643,648,3.3);cut(b,cylinder((x,-103,657),(x,-97,657),2.75));replace_world(o,b,'blue')
 harness=next(o for o in root.occurrences if o.name.startswith('14_'));fixed=next(o for o in harness.component.occurrences if o.name.startswith('固定支撑'))
 battery_wire=next(o for o in fixed.component.occurrences if o.name.startswith('辅助电池至电源分配'))
 replace_wire_world(battery_wire,[(-110,-190,280),(-140,-190,280),(-165,-100,230),(-165,195,215),(-55,195,215),(-55,110,215)],3.5,'red',fixed.component)
 controller_wire=next(o for o in fixed.component.occurrences if o.name.startswith('控制器供电及485'))
 replace_wire_world(controller_wire,[(-55,110,215),(-55,195,215),(-165,195,215),(-165,95,235),(-165,75,260),(-150,75,278),(-120,75,278)],2.5,'purple',fixed.component)
 lengths=[]
 for state in harness.component.occurrences:
  if not state.name.startswith(('收回_h0','升起_h300')):continue
  h=300 if state.name.startswith('升起') else 0
  routes=[('腕部相机USB',-10,2.5,'cyan',[(115,70,660),(70,75,730),(65,65,820),(65,65,955),(70,85,995),(70,150,1015),(70,320,1015),(55,360,1030),(50,400,1040),(45,435,1060),(20,423,1088),(15,418,1079)]),('Top相机USB',-3,2.5,'green',[(115,70,660),(115,-30,710),(28,-65,740),(28,-65,1110),(28,-55,1165),(30,-30,1184),(26,-30,1184)]),('机械臂USB',4,2.5,'blue',[(115,70,660),(90,80,680),(-70,80,680),(-70,50,680)]),('机械臂12V供电',11,3.5,'red',[(115,75,650),(80,75,680),(65,50,680)])]
  for prefix,dx,r,col,tail in routes:
   o=next(o for o in state.component.occurrences if o.name.startswith(prefix+'_上部路径'))
   ps=[(135+dx,50,620),(135+dx,50,628)]+tail;ps=[(x,y,z+h) for x,y,z in ps];replace_wire_world(o,ps,r,col,state.component)
   if h==0:lengths.append({'name':prefix,'upper_route_mm':sum(math.sqrt(sum((a[i]-b[i])**2 for i in range(3))) for a,b in zip(ps,ps[1:]))})
 # Update the endpoint copy after the structural correction.
 for o in list(root.occurrences):
  if o.name.startswith('15_'):o.deleteMe()
 attr=root.attributes.itemByName('PickerIntegration','lift_endpoint_v1')
 if attr:attr.deleteMe()
 for o in root.allOccurrences:
  if o.name.startswith(('Plug相机座','Top相机头_')):
   for b in o.component.bRepBodies:b.appearance=color('cyan')
 save_json('crossing_refinement.json',{'changes':['Repositioned four ROCK mounting standoffs at explicit official-DXF coordinates and regenerated bolts','Narrowed rear support feet to X60..80 and -80..-60 to clear carrier lip','Moved battery/controller fixed cables around tray edges and support posts','Added 8mm straight strain-relief lead at moving chain end','Moved both camera USB terminal stubs outside their plate/PCB envelopes'],'upper_routes':lengths})
 finish_stage('crossings_v1')
except:
 note(traceback.format_exc());save_json('crossings_error.json',{'error':traceback.format_exc()})
