from pathlib import Path
import traceback,adsk.core,adsk.fusion
scripts=Path('/Users/zxwang/repos/PingTi-Arm/fusion/mobile_picker/scripts')
try:
 exec((scripts/'finish_camera_parts.py').read_text(encoding='utf-8'))
 assert stage_done('camera_parts_v1'),'Camera parts failed'
 exec((scripts/'refine_integrated_mounts.py').read_text(encoding='utf-8'))
 assert stage_done('mount_refinements_v1'),'Mount refinements failed'
 exec((scripts/'create_lift_endpoint_reference.py').read_text(encoding='utf-8'))
 assert stage_done('lift_endpoint_v1'),'Lift reference failed'
 app.activeDocument.save('移动采摘机器人：Plug-in相机避让、Top相机架、主控/控制器安装位、24V辅助电池与300mm行程线束布局；待最终复核')
 note('INTEGRATED_GEOMETRY_CHECKPOINT_SAVED')
except:
 (Path('/Users/zxwang/repos/PingTi-Arm/fusion/mobile_picker/integration')/'geometry_finish_error.txt').write_text(traceback.format_exc(),encoding='utf-8');print(traceback.format_exc())
