import adsk.core,adsk.fusion,json,traceback
from pathlib import Path
app=adsk.core.Application.get();out=Path('/Users/zxwang/repos/PingTi-Arm/fusion/mobile_picker/integration')
def xyz(p):return [p.x*10,p.y*10,p.z*10]
def bb(b):return [xyz(b.boundingBox.minPoint),xyz(b.boundingBox.maxPoint)]
try:
 old=app.activeDocument
 opts=app.importManager.createSTEPImportOptions('/Users/zxwang/repos/SO-ARM100/Optional/Wrist_Cam_Plug_Mount_32x32_UVC_Module/stl/SO-ARM100 Plug camera.step')
 doc=app.importManager.importToNewDocument(opts);d=adsk.fusion.Design.cast(doc.products.itemByProductType('DesignProductType'));r=d.rootComponent
 bodies=list(r.bRepBodies)
 for o in r.allOccurrences:bodies.extend(list(o.bRepBodies))
 results=[]
 for b in bodies:
  calc=b.meshManager.createMeshCalculator();calc.surfaceTolerance=.003;m=calc.calculate();cyls=[];planes=[]
  for f in b.faces:
   g=f.geometry
   if g.surfaceType==adsk.core.SurfaceTypes.CylinderSurfaceType:cyls.append({'origin':xyz(g.origin),'axis':[g.axis.x,g.axis.y,g.axis.z],'radius_mm':g.radius*10,'area_mm2':f.area*100,'bbox':bb(f)})
   if g.surfaceType==adsk.core.SurfaceTypes.PlaneSurfaceType:planes.append({'origin':xyz(g.origin),'normal':[g.normal.x,g.normal.y,g.normal.z],'area_mm2':f.area*100,'bbox':bb(f)})
  results.append({'name':b.name,'bbox':bb(b),'volume_mm3':b.volume*1000,'nodes_mm':[x*10 for x in m.nodeCoordinatesAsDouble],'triangles':list(m.nodeIndices),'cylinders':cyls,'planes':sorted(planes,key=lambda x:-x['area_mm2'])})
 (out/'plugin_step_inspection.json').write_text(json.dumps(results,ensure_ascii=False),encoding='utf-8')
 doc.close(False);old.activate()
 print('PLUGIN_STEP_INSPECTION_OK '+str(len(results)))
except:
 (out/'plugin_inspection_error.txt').write_text(traceback.format_exc(),encoding='utf-8');print(traceback.format_exc())
