exec(open('/Users/zxwang/repos/PingTi-Arm/fusion/mobile_picker/scripts/integration_common.py',encoding='utf-8').read())
import re
try:
 if stage_done('lift_endpoint_v1'):raise RuntimeError('Endpoint reference already complete')
 refs=component(root,'15_升起300mm终点检查参考_默认隐藏','reference_pose');rc=refs.component;groups={}
 for key in ['立柱_两级各150mm示意','上部总装_上移300mm','上部紧固件_上移300mm']:
  o=component(rc,key,'reference_pose');groups[key]=(o,[])
 count=0;assumptions=[]
 original=list(root.allOccurrences)
 for o in original:
  top=o.fullPathName.split('+')[0];delta=None;key=None
  if top.startswith('03_'):
   key='立柱_两级各150mm示意';delta=0
   if 'JC35TM3-IT' in o.name or o.name.startswith(('00_6:','JC35EM-E-XIANKA','M5-12-')):delta=300
   elif 'JC35TM3-MT' in o.name:delta=150
   elif 'JC35E-3A-HK' in o.name:
    match=re.search(r':(\d+)$',o.name);index=int(match.group(1)) if match else 0
    if 9<=index<=16:delta=300
    elif 17<=index<=32:delta=150
  elif top.startswith(('05_','06_','07_','10_')):key='上部总装_上移300mm';delta=300
  elif top.startswith('08_'):
   bb=bounds(o)
   if bb[0][2]>600:key='上部紧固件_上移300mm';delta=300
  if delta is None:continue
  target,records=groups[key]
  for b in o.component.bRepBodies:
   q=translated(moved(b,o.transform2),z=delta)
   records.append((q,o.name+'_'+b.name,b.appearance));count+=1
 for target,records in groups.values():
  bf=target.component.features.baseFeatures.add();bf.startEdit();created=[]
  for q,name,a in records:created.append((target.component.bRepBodies.add(q,bf),name,a))
  bf.finishEdit()
  for b,name,a in created:b.name=name;b.appearance=a
 refs.isLightBulbOn=False
 parameter=des.userParameters.itemByName('Lift_Stroke')
 if not parameter:parameter=des.userParameters.add('Lift_Stroke',adsk.core.ValueInput.createByString('300 mm'),'mm','用户确认行程；终点检查参考，不代表厂家内部级间运动机构已验证')
 save_json('lift_endpoint_reference.json',{'component':refs.name,'copied_bodies':count,'stroke_mm':300,'assumptions':['Current source pose treated as retracted','Two-stage extension illustrated as 150mm middle and 300mm inner/top displacement; manufacturer internal mechanism not verified'],'interaction':'Toggle endpoint reference together with h300 chain state; original mechanical groups hidden for the raised review view','parametric_motion':'Reference poses, not a driven lift mechanism','default_visible':False})
 finish_stage('lift_endpoint_v1')
except:
 note(traceback.format_exc());save_json('lift_endpoint_error.json',{'error':traceback.format_exc()})
