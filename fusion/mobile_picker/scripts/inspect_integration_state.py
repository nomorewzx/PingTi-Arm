import adsk.core,adsk.fusion,json,traceback,math
from pathlib import Path
app=adsk.core.Application.get();d=adsk.fusion.Design.cast(app.activeProduct);r=d.rootComponent;o=Path('/Users/zxwang/repos/PingTi-Arm/fusion/mobile_picker/integration')
def xyz(p):return [p.x*10,p.y*10,p.z*10]
try:
 data={'document':app.activeDocument.name,'joints':[],'occurrences':[]}
 for top in r.occurrences:
  data['occurrences'].append({'name':top.name,'bbox':[xyz(top.boundingBox.minPoint),xyz(top.boundingBox.maxPoint)]})
  for j in top.component.asBuiltJoints:
   v={'name':j.name,'one':j.occurrenceOne.name,'two':j.occurrenceTwo.name,'type':j.jointMotion.jointType}
   if j.geometry:v['origin_mm']=xyz(j.geometry.origin)
   m=adsk.fusion.RevoluteJointMotion.cast(j.jointMotion)
   if m:
    v['axis']=[m.rotationAxisVector.x,m.rotationAxisVector.y,m.rotationAxisVector.z];v['value_rad']=m.rotationValue
    v['limits']={'min':m.rotationLimits.minimumValue,'max':m.rotationLimits.maximumValue,'min_enabled':m.rotationLimits.isMinimumValueEnabled,'max_enabled':m.rotationLimits.isMaximumValueEnabled}
   data['joints'].append(v)
 (o/'current_state.json').write_text(json.dumps(data,ensure_ascii=False,indent=2),encoding='utf-8');print('INTEGRATION_STATE_OK')
except:print(traceback.format_exc())
