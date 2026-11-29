exec(open('/Users/zxwang/repos/PingTi-Arm/fusion/mobile_picker/scripts/integration_common.py',encoding='utf-8').read())
def replace_body(o,body,col='silver'):
 old=list(o.component.bRepBodies);bf=o.component.features.baseFeatures.add();bf.startEdit();b=o.component.bRepBodies.add(body,bf);bf.finishEdit();b.appearance=color(col)
 for x in old:x.deleteMe()
try:
 if stage_done('mount_refinements_v1'):raise RuntimeError('Mount refinements already complete')
 top=next(o for o in root.occurrences if o.name.startswith('10_'));tc=top.component
 feet=[o for o in tc.occurrences if o.name.startswith('后横梁L支架_')]
 for o in feet:
  bb=bounds(o);x=(bb[0][0]+bb[1][0])/2
  b=box(x-10,-101,644,x+10,-43,647);union(b,box(x-10,-101,646.9,x+10,-98,675));drill(b,[(x,-50)],643,648,3.3);cut(b,cylinder((x,-103,657),(x,-97,657),2.75));replace_body(o,b,'blue')
 for sign in [-1,1]:
  x=sign*30;add(tc,'加强角码底槽M5螺母',cut(box(x-5,-93,661.3,x+5,-83,665.1),zc(x,-88,661,666,2.1)),'black','fastener')
  xa,xb=sorted([sign*4.3,sign*8.1]);add(tc,'加强角码立杆侧M5螺母',cut(box(xa,-93,682,xb,-83,692),cylinder((sign*4,-88,687),(sign*9,-88,687),2.1)),'black','fastener')
 compute=next(o for o in root.occurrences if o.name.startswith('11_'));cc=compute.component;positions=[]
 for o in list(cc.occurrences):
  if o.name.startswith('ROCK_M2p5金属隔柱'):
   bb=bounds(o);x=(bb[0][0]+bb[1][0])/2;y=(bb[0][1]+bb[1][1])/2;positions.append((x,y));replace_body(o,ring((x,y,239),(x,y,247),5,2.05))
  if o.name.startswith('ROCK_M2p5安装螺钉'):o.deleteMe()
 for x,y in positions:
  add(cc,'ROCK_M2p5上垫片',ring((x,y,248.6),(x,y,249.6),5,2.7),'silver','fastener');screw(cc,'ROCK_M2p5x6_上固定',(x,y,243.6),(x,y,249.6),2.5,2);screw(cc,'ROCK_M2p5x6_下固定',(x,y,242),(x,y,236),2.5,2)
 harness=next(o for o in root.occurrences if o.name.startswith('14_'));fixed=next(o for o in harness.component.occurrences if o.name.startswith('固定支撑'))
 for z in [230,242,535]:add(fixed.component,'导向立杆侧槽M5螺母',cut(box(104.3,-55,z-5,108.1,-45,z+5),cylinder((104,-50,z),(109,-50,z),2.1)),'black','fastener')
 # The battery terminal location is not supplied; keep its route outside the catalog pack envelope.
 cable=next(o for o in fixed.component.occurrences if o.name.startswith('辅助电池至电源分配'))
 for b in list(cable.component.bRepBodies):
  bb=bounds(b)
  if bb[1][0]>-105:
   # These are only the first segment and its corner sphere; move the segment's start outboard by trimming at X=-106.
   q=tm.copy(b);cut(q,box(-106,-220,230,-90,-170,300));bf=cable.component.features.baseFeatures.add();bf.startEdit();nb=cable.component.bRepBodies.add(q,bf);bf.finishEdit();nb.appearance=color('red');b.deleteMe();break
 finish_stage('mount_refinements_v1')
except:
 note(traceback.format_exc());save_json('mount_refinements_error.json',{'error':traceback.format_exc()})
