"""Run inside Fusion's Python console. Inspect only; never save the design."""
import adsk.core,adsk.fusion,json,math,traceback
from pathlib import Path

app=adsk.core.Application.get()
des=adsk.fusion.Design.cast(app.activeProduct)
root=des.rootComponent
out=Path('/Users/zxwang/repos/PingTi-Arm/Simulation/mobile_picker/outputs/fusion_gripper_audit')
out.mkdir(parents=True,exist_ok=True)

def xyz(p):return [p.x*10,p.y*10,p.z*10]
def bbox(b):return [xyz(b.boundingBox.minPoint),xyz(b.boundingBox.maxPoint)]
def pt(x,y,z):return adsk.core.Point3D.create(x/10,y/10,z/10)

visibility=[(o,o.isLightBulbOn) for o in root.allOccurrences]
view=app.activeViewport
original_camera=view.camera
original_style=view.visualStyle
motion=None
try:
    arm=next(o for o in root.occurrences if o.name.startswith('06_'))
    joint=next(j for j in arm.component.asBuiltJoints if j.name=='gripper_moving').createForAssemblyContext(arm)
    motion=adsk.fusion.RevoluteJointMotion.cast(joint.jointMotion)
    original_angle=motion.rotationValue
    motion.rotationValue=0.;adsk.doEvents();view.refresh()
    parts=[]
    for o in root.allOccurrences:
        if o.fullPathName.startswith('06_') and o.name.split(':')[0] in ['gripper_mount','moving_gripper','STS3215_gripper']:
            item={'path':o.fullPathName,'transform_cm':list(o.transform2.asArray()),'world_bounds_mm':bbox(o),'bodies':[]}
            for b in o.component.bRepBodies:
                calc=b.meshManager.createMeshCalculator();calc.surfaceTolerance=.002
                mesh=calc.calculate()
                item['bodies'].append({'name':b.name,'local_bounds_mm':bbox(b),'volume_mm3':b.volume*1000,'nodes_local_mm':[x*10 for x in mesh.nodeCoordinatesAsDouble],'triangles':list(mesh.nodeIndices)})
            parts.append(item)
    assert len(parts)==3,len(parts)
    info={'document':app.activeDocument.name,'source_archive':'fusion/mobile_picker/integration/exports/Mobile_Picker_Integrated_20261102.f3d','saved_to_source':False,'reference_raw_angle_deg':0.,'joint':{'name':joint.name,'minimum_deg':math.degrees(motion.rotationLimits.minimumValue),'maximum_deg':math.degrees(motion.rotationLimits.maximumValue)},'parts':parts,'captures':[]}
    (out/'native_geometry.json').write_text(json.dumps(info,ensure_ascii=False),encoding='utf-8')
    # Isolate the native gripper, its motor and the installed plug-in camera.
    for o,visible in visibility:
        path=o.fullPathName
        keep=path.startswith('06_') and ('+' not in path or any(s in path for s in ['+gripper_mount:','+moving_gripper:','+STS3215_gripper:','+09_Plug']))
        o.isLightBulbOn=keep
    view.visualStyle=adsk.core.VisualStyles.ShadedWithVisibleEdgesOnlyVisualStyle
    def shot(name,eye,up):
        c=view.camera;c.cameraType=adsk.core.CameraTypes.OrthographicCameraType
        c.target=pt(-36,473,1034);c.eye=pt(*eye);c.upVector=adsk.core.Vector3D.create(*up)
        c.isFitView=False;c.setExtents(20,16);view.camera=c;view.refresh()
        assert view.saveAsImageFile(str(out/name),1200,960)
    info['pose_checks']=[]
    for pct in [0,25,50,75,100]:
        motion.rotationValue=math.radians(-12+1.02*pct);adsk.doEvents();view.refresh()
        moving=next(o for o in root.allOccurrences if o.fullPathName.startswith('06_') and o.name.startswith('moving_gripper:'))
        info['pose_checks'].append({'nominal_opening_pct':pct,'reported_raw_angle_deg':math.degrees(motion.rotationValue),'moving_world_transform_cm':list(moving.transform2.asArray())})
        shot('fusion_side_%03d.png'%pct,(280,473,1034),(0,0,1))
        shot('fusion_top_%03d.png'%pct,(-36,473,1350),(0,1,0))
        info['captures'].extend(['fusion_side_%03d.png'%pct,'fusion_top_%03d.png'%pct])
    # A native isolated motor view makes its flange recognizable as solid CAD.
    for o,_ in visibility:
        if o.fullPathName.startswith('06_') and '+' in o.fullPathName:
            o.isLightBulbOn='+STS3215_gripper:' in o.fullPathName
    shot('fusion_servo_only.png',(180,650,1150),(0,0,1))
    info['captures'].append('fusion_servo_only.png')
    (out/'native_geometry.json').write_text(json.dumps(info,ensure_ascii=False),encoding='utf-8')
    print('NATIVE_GRIPPER_AUDIT_COMPLETE',len(parts),'parts',len(info['captures']),'views; source not saved')
except:
    (out/'error.txt').write_text(traceback.format_exc());print(traceback.format_exc())
finally:
    if motion:motion.rotationValue=original_angle;adsk.doEvents()
    for o,visible in visibility:
        try:o.isLightBulbOn=visible
        except:pass
    view.camera=original_camera;view.visualStyle=original_style;view.refresh()
