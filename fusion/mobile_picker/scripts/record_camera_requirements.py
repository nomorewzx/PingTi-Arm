"""Inspect supplied STL references and record the 300 mm stroke; no CAD modification."""
from pathlib import Path
import json,struct,hashlib,collections
import numpy as np
from PIL import Image,ImageDraw,ImageFont
OUT=Path('/Users/zxwang/repos/PingTi-Arm/fusion/mobile_picker/integration');OUT.mkdir(exist_ok=True)
BASE=Path('/Users/zxwang/repos/SO-ARM100/Optional')
specs=[('wrist','Wrist_Cam_Plug_Mount_32x32_UVC_Module/stl/SO-ARM100_Plug_camera.stl',[-.906307787,-.4226182617,0],56.75),('overhead','Overhead_Cam_Mount_32x32_UVC_Module/stl/cam_mount_top.stl',[.4226182617,-.906307787,0],-315.83)]
report={'updated_date':'2026-11-02','cad_baseline':'Mobile_Picker_Assembly_A_20261028 V7','cad_modified':False,'lift':{'stroke_mm':300,'source':'user_confirmed','cad_retracted_arm_mount_z_mm':644,'extended_arm_mount_z_mm':944,'height_assumption':'Existing CAD pose is the fully retracted pose; extended height is inferred, not supplier verified','full_travel_validated':False},'camera_references':[],'layout':{'main_controller':'Fixed to chassis; ROCK 5B+ case and cooling package not yet selected','lift_controller':'Fixed to chassis; seller exact dimensions and RS485 protocol still required','overhead_mount':'Preferred on lift top platform; frame does not rotate with arm joints; mast length and field of view unresolved','wrist_mount':'User-selected plug-in attachment; retain existing gripper_mount. Use locating boss plus screw retention; current-pose fit study found a small interference with moving_gripper, and retention pilot holes/full motion remain unresolved','moving_harness':'Separate 300 mm lift motion from arm joint motion; cable and carrier lengths unresolved until end points, bend radius, and motion range are selected'},'not_yet_verified':['Exact camera models and lens/connector envelopes','Plug-in camera: 0.2585 mm3 interference with moving_gripper at nominal bore-aligned pose; retention holes and full jaw/arm motion need validation','Overhead support adapter and complete arm occlusion envelope','Lift controller model, DC input range, dimensions and RS485 position commands','Full stroke swept volume, cable flex and vehicle stability']}
try:font_path='/System/Library/Fonts/PingFang.ttc';ImageFont.truetype(font_path,20)
except:font_path='/System/Library/Fonts/Supplemental/Arial Unicode.ttf'
def font(n):return ImageFont.truetype(font_path,n)
canvas=Image.new('RGB',(1600,1050),'#f5f7fa');draw=ImageDraw.Draw(canvas)
draw.text((48,28),'相机安装件参考核对',font=font(36),fill='#192a3c')
draw.text((48,80),'来自用户指定 STL；以 mm 解释。仅核对参考几何，尚未替换 Fusion 总装部件。',font=font(21),fill='#526273')
for ix,(key,relative,norm,target) in enumerate(specs):
 p=BASE/relative;raw=p.read_bytes();count=struct.unpack_from('<I',raw,80)[0]
 assert len(raw)==84+count*50,'Unexpected STL format'
 tri=np.array([struct.unpack_from('<12fH',raw,84+i*50)[3:12] for i in range(count)]).reshape(-1,3,3)
 vertices=tri.reshape(-1,3);normal=np.array(norm);normal/=np.linalg.norm(normal)
 mask=np.max(np.abs(tri@normal-target),axis=1)<.035
 edges=collections.Counter()
 for face in tri[mask]:
  keys=[tuple(np.round(v,3)) for v in face]
  for a,b in zip(keys,keys[1:]+keys[:1]):edges[tuple(sorted([a,b]))]+=1
 graph=collections.defaultdict(set)
 for (a,b),n in edges.items():
  if n==1:graph[a].add(b);graph[b].add(a)
 seen=set();loops=[]
 for start in graph:
  if start in seen:continue
  stack=[start];pts=[]
  while stack:
   a=stack.pop()
   if a in seen:continue
   seen.add(a);pts.append(a);stack.extend(graph[a]-seen)
  loops.append(np.array(pts))
 basis0=np.array([0,0,1]);basis1=np.cross(normal,basis0)
 holes=[]
 for points in loops:
  if len(points)<8:continue
  uv=np.column_stack([points@basis0,points@basis1]);A=np.column_stack([2*uv,np.ones(len(uv))]);b=(uv**2).sum(1)
  solution=np.linalg.lstsq(A,b,rcond=None)[0];center=solution[:2];r2=solution[2]+center@center
  if r2<=0:continue
  radius=float(np.sqrt(r2));error=float(np.sqrt(np.mean((np.linalg.norm(uv-center,axis=1)-radius)**2)))
  if .8<radius<1.2 and error<.06:holes.append({'center_on_face_uv_mm':center.tolist(),'diameter_mm':2*radius,'circle_fit_rms_mm':error})
 assert len(holes)==4,(key,len(holes))
 centers=np.array([h['center_on_face_uv_mm'] for h in holes]);pitch=np.ptp(centers,axis=0)
 info={'name':key,'source_path':str(p),'source_sha256':hashlib.sha256(raw).hexdigest(),'triangle_count':count,'interpreted_units':'mm; STL itself is unitless','bbox_mm':[vertices.min(0).tolist(),vertices.max(0).tolist()],'size_mm':np.ptp(vertices,axis=0).tolist(),'nominal_module_size_mm':[32,32],'camera_mount_holes':holes,'camera_hole_pitch_mm_approx':pitch.tolist(),'source_fastener':'4 x M2 for camera; 4 x M2 for retention per original README' if key=='wrist' else '4 x M2 for camera per original README','scope':'Plug-in attachment; retain original gripper_mount; candidate needs small interference relief and retention-hole check' if key=='wrist' else 'Top segment only; not a complete overhead support'}
 report['camera_references'].append(info)
 # Render the actual triangulated surface with an orthographic engineering view.
 # Bring each part's length approximately vertical without altering its geometry.
 if key=='wrist':
  axes=np.array([[1,0,0],[0,-1,0],[0,0,-1]],float)
 else:axes=np.array([[0,0,1],[0,1,0],[-1,0,0]],float)
 center=(vertices.min(0)+vertices.max(0))/2;canonical=(tri-center)@axes.T
 eye=np.array([1.0,-1.6,1.1]);eye/=np.linalg.norm(eye);up=np.array([0,1,0]);right=np.cross(up,eye);right/=np.linalg.norm(right);up2=np.cross(eye,right)
 projected=np.stack([canonical@right,canonical@up2],axis=-1);lo=projected.reshape(-1,2).min(0);hi=projected.reshape(-1,2).max(0)
 panel_x=40+ix*790;draw.rounded_rectangle((panel_x,132,panel_x+740,930),radius=18,fill='white',outline='#d9e2ec',width=2)
 draw.text((panel_x+28,154),'腕部 Plug-in 可拆卸相机座' if key=='wrist' else 'Top 相机顶部段',font=font(28),fill='#192a3c')
 scale=min(630/(hi[0]-lo[0]),545/(hi[1]-lo[1]));pixel=(projected-(hi+lo)/2)*[scale,-scale]+[panel_x+370,495]
 depth=canonical@eye;normals=np.cross(canonical[:,1]-canonical[:,0],canonical[:,2]-canonical[:,0]);mag=np.linalg.norm(normals,axis=1);normals/=np.maximum(mag[:,None],1e-10)
 lamp=np.array([.3,.8,1.0]);lamp/=np.linalg.norm(lamp);shades=.42+.58*np.abs(normals@lamp)
 base_color=np.array([46,139,174]) if key=='wrist' else np.array([212,143,47])
 for idx in np.argsort(depth.mean(1)):
  draw.polygon([tuple(q) for q in pixel[idx]],fill=tuple((base_color*shades[idx]).astype(int)))
 sz=np.ptp(vertices,axis=0)
 draw.text((panel_x+28,795),'STL 外形包络：'+' × '.join(f'{x:.1f}' for x in sz)+' mm',font=font(21),fill='#344b62')
 draw.text((panel_x+28,837),'相机孔距约 '+' × '.join(f'{x:.1f}' for x in pitch)+' mm；4 × M2',font=font(21),fill='#344b62')
 draw.text((panel_x+28,879),'保留原夹爪件；需修正局部干涉并核对固定孔。' if key=='wrist' else '还需中间支撑与底部接口，不能单独装到平台。',font=font(20),fill='#526273')
draw.text((48,962),'已确认升降行程 300 mm；相机实际镜头、USB 插头和运动线束仍需核对。',font=font(23),fill='#192a3c')
canvas.save(OUT/'camera_reference_review.png')
(OUT/'requirements.json').write_text(json.dumps(report,ensure_ascii=False,indent=2),encoding='utf-8')
status_path=OUT.parent/'status.json';status=json.loads(status_path.read_text(encoding='utf-8'));status['integration_requirements']='integration/requirements.json';status['user_confirmed_lift_stroke_mm']=300;status['camera_reference_review']='integration/camera_reference_review.png';status['electrical_and_camera_layout']='requirements_recorded_not_modeled';status['wrist_camera_mount']='plug_in_selected_fit_refinement_needed';status_path.write_text(json.dumps(status,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
for c in report['camera_references']:print(c['name'],'bbox',np.round(c['size_mm'],2).tolist(),'hole_pitch',np.round(c['camera_hole_pitch_mm_approx'],3).tolist())
print('REQUIREMENTS_AND_REFERENCE_REVIEW_SAVED')
