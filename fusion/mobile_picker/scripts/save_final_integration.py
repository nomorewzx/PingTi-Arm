from pathlib import Path
scripts=Path('/Users/zxwang/repos/PingTi-Arm/fusion/mobile_picker/scripts')
exec((scripts/'capture_integration_views.py').read_text(encoding='utf-8'))
exec((scripts/'export_integrated_assembly.py').read_text(encoding='utf-8'))
print('FINAL_INTEGRATED_DELIVERABLES_READY')
