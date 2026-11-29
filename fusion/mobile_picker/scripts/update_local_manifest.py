from pathlib import Path
import json,hashlib,re
out=Path('/Users/zxwang/repos/PingTi-Arm/fusion/mobile_picker')
res=json.loads((out/'export_results.json').read_text());verify=json.loads((out/'verification.json').read_text());fast=json.loads((out/'fastener_clearances.json').read_text())
assert res.get('f3d') and res.get('step') and res['local_saved_version']>=5,res
assert verify['status']=='verified_geometry' and not verify['feature_issues'],verify
fcheck=verify['t_slot_fastener_check'];assert fcheck['fasteners']==20 and not fcheck['interferences'] and not fcheck['errors'],fcheck
assert min(v['clearance'] for v in fcheck['measured_axial_clearances_mm'])>=.29
manifest={'fusion_document':'Mobile_Picker_Assembly_A_20261028','fusion_web_url':res['fusion_web_url'],'exported_version':res['local_saved_version'],'files':[],'pending_refinement':None,'design_stage':'CAD interface assembly; physical strength, manufacturer mounting approval and stability validation pending'}
for name in ['Mobile_Picker_Assembly_A.f3d','Mobile_Picker_Assembly_A.step','assembly_overview.png']:
 p=out/name;manifest['files'].append({'name':name,'bytes':p.stat().st_size,'sha256':hashlib.sha256(p.read_bytes()).hexdigest()})
(out/'artifact_manifest.json').write_text(json.dumps(manifest,ensure_ascii=False,indent=2))
status=json.loads((out/'status.json').read_text());status.update(stage='cad_assembly_complete',exported_version=res['local_saved_version'],blocker=None,fasteners_refined=20,geometry_verified=True,manufacture_ready=False);(out/'status.json').write_text(json.dumps(status,ensure_ascii=False,indent=2))
p=out/'README.md';s=p.read_text();s=re.sub(r'尚待最后修正：.*?\n\n',f"已完成最终紧固件修正并导出 Fusion V{res['local_saved_version']}：20 处 T 槽螺钉完成长度/薄垫片调整。原生实体尺寸读回的槽底轴向间隙为 0.3–0.8 mm，20 个螺钉包络与 4 根型材经实体求交检查未发现大于 0.01 mm³ 的穿透，且无求交错误。数据见 `fastener_clearances.json` 与 `verification.json`。此间隙基于通用 2020 截面，采购后须按实际截面、T 螺母高度复核。\n\n",s,flags=re.S)
s=s.replace('8 个 M5 与 T 螺母；200×180×8 转接板','8 个 M5×10、1 mm 薄垫片与 T 螺母；200×180×8 转接板')
s=s.replace('每片 2 个 M5 T 槽连接。','每片 2 个 M5×10 T 槽连接，配 0.5 mm 薄垫片。')
s=s.replace('- 紧固件为简化螺纹包络','- 下转接板 8 个 M5×10，配 Ø9×Ø5.4×1 薄垫片，沉台 Ø9.4；角连接片 8 个、压脚侧面 4 个 M5×10，配 Ø9×Ø5.4×0.5 薄垫片。下板螺钉头局部高出板面，避开立柱底部轮廓；复装时保留工具空间。\n- 紧固件为简化螺纹包络')
s+='\n最终可评审文件：`Mobile_Picker_Assembly_A.f3d`（保留组件与关节）、`Mobile_Picker_Assembly_A.step`（几何交换）、`assembly_overview.png`（总装预览）。\n'
p.write_text(s)
print(json.dumps({'stage':'cad_assembly_complete','version':res['local_saved_version'],'fasteners_checked':fcheck['fasteners'],'file_sizes':[f['bytes'] for f in manifest['files']]},ensure_ascii=False))
