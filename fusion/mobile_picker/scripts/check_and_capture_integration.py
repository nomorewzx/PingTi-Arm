from pathlib import Path
import traceback
scripts=Path('/Users/zxwang/repos/PingTi-Arm/fusion/mobile_picker/scripts')
try:
 exec((scripts/'export_camera_stl_mesh.py').read_text(encoding='utf-8'))
 exec((scripts/'verify_integration.py').read_text(encoding='utf-8'))
 exec((scripts/'capture_integration_views.py').read_text(encoding='utf-8'))
 print('INTEGRATION_REVIEW_ARTIFACTS_READY')
except:
 (Path('/Users/zxwang/repos/PingTi-Arm/fusion/mobile_picker/integration')/'review_error.txt').write_text(traceback.format_exc(),encoding='utf-8');print(traceback.format_exc())
