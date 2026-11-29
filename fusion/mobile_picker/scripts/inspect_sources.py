import adsk.core, adsk.fusion, json, traceback
from pathlib import Path
OUT=Path('/Users/zxwang/repos/PingTi-Arm/fusion/mobile_picker')
app=adsk.core.Application.get()
def xyz(p): return [round(p.x*10,4), round(p.y*10,4), round(p.z*10,4)]
def bb(b):
    q=b.boundingBox
    return [xyz(q.minPoint),xyz(q.maxPoint)]
def geo(b):
    planes=[]; cylinders=[]
    for f in b.faces:
        g=f.geometry
        if g.surfaceType==adsk.core.SurfaceTypes.PlaneSurfaceType:
            planes.append({'area_mm2':round(f.area*100,3),'origin':xyz(g.origin),'normal':[round(g.normal.x,4),round(g.normal.y,4),round(g.normal.z,4)],'bbox':bb(f)})
        elif g.surfaceType==adsk.core.SurfaceTypes.CylinderSurfaceType:
            cylinders.append({'origin':xyz(g.origin),'axis':[round(g.axis.x,4),round(g.axis.y,4),round(g.axis.z,4)],'r_mm':round(g.radius*10,4),'bbox':bb(f)})
    return {'planes':sorted(planes,key=lambda p:-p['area_mm2'])[:16], 'cylinders':cylinders}
res=[]
try:
    for doc in app.documents:
        d=adsk.fusion.Design.cast(doc.products.itemByProductType('DesignProductType'))
        if not d: continue
        r=d.rootComponent
        di={'name':doc.name,'datafile':{'id':doc.dataFile.id,'name':doc.dataFile.name,'version':doc.dataFile.versionNumber} if doc.dataFile else None,'bbox':bb(r),'root_bodies':[], 'occurrences':[]}
        for b in r.bRepBodies:
            di['root_bodies'].append({'name':b.name,'bbox':bb(b),'visible':b.isVisible, **geo(b)})
        for o in r.allOccurrences:
            bs=[]
            for b in o.bRepBodies:
                bs.append({'name':b.name,'bbox':bb(b),'visible':b.isVisible, **geo(b)})
            di['occurrences'].append({'name':o.fullPathName,'transform':list(o.transform2.asArray()),'bodies':bs})
        res.append(di)
    (OUT/'source_inspection.json').write_text(json.dumps(res,ensure_ascii=False,indent=2))
    print('Inspection saved: '+str(len(res))+' documents')
except:
    (OUT/'inspect_error.txt').write_text(traceback.format_exc()); print(traceback.format_exc())
