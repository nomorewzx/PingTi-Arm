exec(open('/Users/zxwang/repos/PingTi-Arm/fusion/mobile_picker/scripts/integration_common.py',encoding='utf-8').read())
import struct
try:
 arm=next(o for o in root.occurrences if o.name.startswith('06_'));w=next(o for o in arm.component.occurrences if o.name.startswith('09_'));mount=next(o for o in w.component.occurrences if o.name.startswith('Plug相机座'))
 placement=adsk.core.Matrix3D.create();placement.setWithArray(json.loads((OUT/'plugin_fit_check.json').read_text(encoding='utf-8'))['transform_gripper_from_plug_cm']);placement.invert()
 top=next(o for o in root.occurrences if o.name.startswith('10_'));head=next(o for o in top.component.occurrences if o.name.startswith('Top相机头_'))
 shift=adsk.core.Matrix3D.create();shift.translation=vector(0,7.8,-112)
 results=[]
 for name,b,transform in [('Wrist_Plug_PingTi_Adapted_v1',mount.component.bRepBodies.item(0),placement),('Top_Camera_2020_Head_v1',head.component.bRepBodies.item(0),shift)]:
  calc=b.meshManager.createMeshCalculator();calc.surfaceTolerance=.001;calc.maxNormalDeviation=.15;mesh=calc.calculate();points=[]
  for p in mesh.nodeCoordinates:
   p.transformBy(transform);points.append((p.x*10,p.y*10,p.z*10))
  indices=mesh.nodeIndices;payload=bytearray(name.encode('ascii').ljust(80,b' '));payload.extend(struct.pack('<I',len(indices)//3))
  for i in range(0,len(indices),3):
   a,bp,c=[points[j] for j in indices[i:i+3]];ab=[bp[k]-a[k] for k in range(3)];ac=[c[k]-a[k] for k in range(3)];n=[ab[1]*ac[2]-ab[2]*ac[1],ab[2]*ac[0]-ab[0]*ac[2],ab[0]*ac[1]-ab[1]*ac[0]];norm=math.sqrt(sum(q*q for q in n));n=[q/norm if norm else 0 for q in n];payload.extend(struct.pack('<12fH',*(n+list(a)+list(bp)+list(c)),0))
  target=EXP/(name+'.stl');target.write_bytes(payload);results.append({'name':name,'triangles':len(indices)//3,'file_bytes':len(payload),'units':'mm','source':'Fusion native result-body triangular mesh, 0.01mm surface deviation','file':str(target),'native_solid':b.isSolid,'native_lumps':b.lumps.count})
 save_json('camera_stl_mesh_exports.json',{'exports':results});note('CAMERA_MM_STL_FILES_WRITTEN')
except:
 note(traceback.format_exc());save_json('camera_stl_error.json',{'error':traceback.format_exc()})
