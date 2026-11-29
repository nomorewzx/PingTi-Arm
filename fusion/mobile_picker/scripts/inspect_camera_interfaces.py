import adsk.core,adsk.fusion,json,traceback
from pathlib import Path
app=adsk.core.Application.get();des=adsk.fusion.Design.cast(app.activeProduct);root=des.rootComponent
out=Path('/Users/zxwang/repos/PingTi-Arm/fusion/mobile_picker/integration');out.mkdir(exist_ok=True)
def xyz(p):return [p.x*10,p.y*10,p.z*10]
def bb(o):return [xyz(o.boundingBox.minPoint),xyz(o.boundingBox.maxPoint)]
try:
 assert app.activeDocument.dataFile.name=='Mobile_Picker_Assembly_A_20261028'
 data={'document':app.activeDocument.name,'occurrences':[]}
 for o in root.allOccurrences:
  if any(o.name.startswith(n) for n in ['gripper_mount:','wrist_link:','STS3215_wrist_roll:','moving_gripper:']):
   d={'name':o.fullPathName,'transform':list(o.transform2.asArray()),'proxy_bbox':bb(o),'bodies':[]}
   for b in o.component.bRepBodies:
    calc=b.meshManager.createMeshCalculator();calc.surfaceTolerance=.005;mesh=calc.calculate()
    d['bodies'].append({'name':b.name,'bbox':bb(b),'nodes_mm':[q*10 for q in mesh.nodeCoordinatesAsDouble],'triangles':list(mesh.nodeIndices)})
   data['occurrences'].append(d)
 (out/'arm_camera_interfaces.json').write_text(json.dumps(data,ensure_ascii=False),encoding='utf-8')
 print('CAMERA_INTERFACE_INSPECTION_OK '+str(len(data['occurrences'])))
except:
 (out/'inspection_error.txt').write_text(traceback.format_exc(),encoding='utf-8');print(traceback.format_exc())
