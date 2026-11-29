from pathlib import Path
scripts=Path('/Users/zxwang/repos/PingTi-Arm/fusion/mobile_picker/scripts')
exec((scripts/'refine_integration_crossings.py').read_text(encoding='utf-8'))
assert stage_done('crossings_v1')
exec((scripts/'create_lift_endpoint_reference.py').read_text(encoding='utf-8'))
exec((scripts/'verify_integration.py').read_text(encoding='utf-8'))
exec((scripts/'capture_integration_views.py').read_text(encoding='utf-8'))
print('REFINEMENT_REVIEW_READY')
