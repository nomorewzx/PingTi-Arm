exec(open('/Users/zxwang/repos/PingTi-Arm/fusion/mobile_picker/scripts/integration_common.py',encoding='utf-8').read())
def wire_component(parent,name,ps,r,col):
 context=next(x for x in root.allOccurrences if x.component.entityToken==parent.entityToken);inv=context.transform2.copy();inv.invert();o=component(parent,name,'cable');bf=o.component.features.baseFeatures.add();bf.startEdit()
 for a,b in zip(ps,ps[1:]):o.component.bRepBodies.add(moved(cylinder(a,b,r),inv),bf)
 for p in ps[1:-1]:o.component.bRepBodies.add(moved(tm.createSphere(point(*p),r/10),inv),bf)
 bf.finishEdit()
 for b in o.component.bRepBodies:b.appearance=color(col)
 return o
try:
 if stage_done('power_branches_v1'):raise RuntimeError('Power branches already updated')
 compute=next(o for o in root.occurrences if o.name.startswith('11_'));battery=next(o for o in root.occurrences if o.name.startswith('12_'));control=next(o for o in root.occurrences if o.name.startswith('13_'));harness=next(o for o in root.occurrences if o.name.startswith('14_'));fixed=next(o for o in harness.component.occurrences if o.name.startswith('固定支撑'))
 dc=next(o for o in compute.component.occurrences if o.name.startswith('电源转换模块_'));dc.component.name='主控12V降压模块_110x55x28_选型预留';dc.component.attributes.add('PickerIntegration','spec','用户确认主控12V；ROCK5B+采用合适的12V USB-C供电，电源能力按主控及USB外设核算')
 add(battery.component,'机械臂12V降压模块_120x80x40_选型预留',box(-60,-210,195,60,-130,235),'purple','reservation','安装在电池托盘下方，额定/峰值输出电流待舵机负载确认')
 add(control.component,'升降24V电源处理_110x55x28_条件预留',box(-157,-55,215,-102,55,243),'purple','reservation','如控制器允许电池全电压范围可直接供电；否则需选稳压24V方案，空间随实际模块复核')
 add(battery.component,'电池保险座与开关_40x25x20_选型预留',box(65,-212,211,105,-187,231),'purple','reservation','支路保险、总开关、接头额定值需按电流选定')
 def fixed_loop(dx):
  points=[]
  for i in range(1,19):
   angle=math.pi*i/18;points.append((135+dx,-100-50*math.cos(angle),555+50*math.sin(angle)))
  return points+[(135+dx,-50,530)]
 updated_lengths=[]
 for prefix,dx,col in [('腕部相机USB',-10,'cyan'),('Top相机USB',-3,'green'),('机械臂USB',4,'blue')]:
  old=next(o for o in fixed.component.occurrences if o.name.startswith(prefix+'_固定段'));old.deleteMe()
  ps=[(50,145+dx,255),(95,145+dx,255),(175+dx,100,260),(175+dx,-150,310),(135+dx,-150,310),(135+dx,-150,555)]+fixed_loop(dx)
  wire_component(fixed.component,prefix+'_固定段_拖链外侧进线',ps,2.5,col);updated_lengths.append({'name':prefix,'fixed_route_mm':sum(math.sqrt(sum((a[i]-b[i])**2 for i in range(3))) for a,b in zip(ps,ps[1:]))})
 armwire=next(o for o in fixed.component.occurrences if o.name.startswith('机械臂12V供电_固定段'));armwire.deleteMe()
 ps=[(65,-170,215),(165,-170,220),(146,-150,310),(146,-150,555)]+fixed_loop(11);wire_component(fixed.component,'机械臂12V供电_固定段_后部独立降压',ps,3.5,'red');updated_lengths.append({'name':'机械臂12V供电','fixed_route_mm':sum(math.sqrt(sum((a[i]-b[i])**2 for i in range(3))) for a,b in zip(ps,ps[1:]))})
 layout=json.loads((OUT/'harness_layout.json').read_text(encoding='utf-8'));upper={x['name']:x['upper_route_mm'] for x in json.loads((OUT/'crossing_refinement.json').read_text(encoding='utf-8'))['upper_routes']}
 for route in layout['cable_routes']:
  match=next(x for x in updated_lengths if x['name']==route['name']);route['fixed_route_mm']=match['fixed_route_mm'];route['upper_route_mm']=upper[route['name']];route['total_route_mm']=route['fixed_route_mm']+760+route['upper_route_mm']
 layout['fixed_feed']='Cables run outside the drag chain and enter from above; nominal 50mm fixed U-turn, avoiding doubled runs inside the carrier';save_json('harness_layout.json',layout)
 wire_component(fixed.component,'电池至后部机械臂降压_固定段',[(-110,-190,280),(-130,-200,260),(-135,-205,220),(-60,-205,215)],3.5,'red')
 wire_component(fixed.component,'主控12V至USB-C_固定段',[(55,120,215),(100,120,225),(105,120,255),(70,145,255),(50,145,255)],2.5,'yellow')
 datawire=next(o for o in fixed.component.occurrences if o.name.startswith('控制器供电及485'));datawire.component.name='升降控制器485通讯_固定路径示意'
 wire_component(fixed.component,'升降24V电池支路_固定段',[(-65,-170,215),(-165,-170,220),(-165,-95,235),(-165,-75,260),(-150,-75,278),(-120,-75,278)],3.5,'red')
 save_json('power_architecture.json',{'user_confirmed':True,'chassis':'Existing independent24V supply retained; USB data to ROCK5B+','added_battery':'BD-AGV2410 nominal24V10Ah catalog envelope; final chemistry/full-charge voltage/current pending','branches':[{'load':'lift column/controller','required_voltage_v':24,'path':'Fused battery branch, optional regulated24V power processing if controller input range requires it','reservation_mm':[110,55,28]},{'load':'ROCK5B+ and USB cameras','required_voltage_v':12,'path':'Independent DC/DC branch -> suitable12V USB-C power interface','reservation_mm':[110,55,28],'power_rating':'At least Radxa requirement plus actual peripheral/startup margin; converter not yet selected'},{'load':'PingTi servos and motor interface','required_voltage_v':12,'path':'Independent DC/DC at rear under battery tray ->12V cable through drag chain','reservation_mm':[120,80,40],'current_rating':'Determine from actual peak/current measurements; not yet selected'}],'not_finalized':['Battery full-charge voltage vs lift controller allowed range','Battery BMS continuous/peak rating vs concurrent lift/servo/compute load','Wire gauge, voltage drop, fuse/connector and charger ratings','Converter thermal dissipation and camera USB power stability']})
 finish_stage('power_branches_v1')
except:
 note(traceback.format_exc());save_json('power_branches_error.json',{'error':traceback.format_exc()})
