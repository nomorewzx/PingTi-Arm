"""Compare fresh native Fusion meshes, source V5 placement and compiled MJCF.

Offline geometry inspection only; this module is never imported by the policy.
"""
import json
from itertools import product
from pathlib import Path
import mujoco
import numpy as np
import trimesh
from scipy.spatial import cKDTree
from trimesh.proximity import closest_point_naive

HERE=Path(__file__).resolve().parent
REPO=HERE.parents[1]
OUT=HERE/'outputs/fusion_gripper_audit'

def main():
    fresh=json.loads((OUT/'native_geometry.json').read_text())
    source=json.loads((REPO/'fusion/mobile_picker/source_inspection.json').read_text())
    source=next(d for d in source if d.get('datafile',{}).get('name')=='PingTi_Arm_5DOF_v5')
    old_fixed=next(o for o in source['occurrences'] if o['name']=='gripper_mount:1')
    native_fixed=next(o for o in fresh['parts'] if '+gripper_mount:' in o['path'])
    assembly=np.array(native_fixed['transform_cm']).reshape(4,4)@np.linalg.inv(np.array(old_fixed['transform']).reshape(4,4))
    assembly[:3,3]*=10
    model=mujoco.MjModel.from_xml_path(str(HERE/'robot_kinematics.xml'));data=mujoco.MjData(model);mujoco.mj_forward(model,data)
    report={'source':'Fresh native Fusion F3D inspection + original V5 Fusion geometry record + STEP-derived STL + compiled MuJoCo mesh','native_source_document':fresh['document'],'original_source_document':source['name'],'assembly_transform_mm':assembly.tolist(),'parts':[],'source_design_saved':False}
    material_file=HERE/'assets/fusion_gripper_materials.json'
    material_map={x['geom']:x for x in json.loads(material_file.read_text())['meshes']} if material_file.exists() else {}
    files={'gripper_mount:1':('roll_arm_0.stl','visual_roll_arm_0'), 'moving_gripper:1':('jaw_arm_0.stl','visual_jaw_arm_0'),'STS3215_gripper:1':('roll_black_0.stl','visual_roll_black_0')}
    for part in fresh['parts']:
        leaf=part['path'].split('+')[-1];file,geom_name=files[leaf]
        body=part['bodies'][0];T=np.array(part['transform_cm']).reshape(4,4);T[:3,3]*=10
        v=np.array(body['nodes_local_mm']).reshape(-1,3)@T[:3,:3].T+T[:3,3]
        native=trimesh.Trimesh(v/1000,np.array(body['triangles']).reshape(-1,3),process=False)
        native.export(OUT/(leaf.split(':')[0]+'_native_world.stl'))
        sim_full=trimesh.load(HERE/'assets'/file,process=True)
        # Each primary part is the largest connected solid in its material group.
        sim=max(sim_full.split(only_watertight=False),key=lambda m:len(m.faces))
        bounds_error=float(np.max(np.abs(native.bounds-sim.bounds))*1000)
        original=next(o for o in source['occurrences'] if o['name']==leaf)['bodies'][0]
        bb=np.array(original['bbox']);corners=np.array(list(product(*zip(bb[0],bb[1]))))
        expected=corners@assembly[:3,:3].T+assembly[:3,3]
        source_error=float(np.max(np.abs(np.array([expected.min(0),expected.max(0)])-native.bounds*1000)))
        # Sample original native vertices and face interiors against the STL
        # surface, not nearest vertices with different tessellation densities.
        rng=np.random.default_rng(42)
        points=np.vstack([native.vertices[rng.choice(len(native.vertices),160,replace=False)],native.triangles_center[rng.choice(len(native.faces),80,replace=False)]])
        distances=[]
        for start in range(0,len(points),20):
            _,d,_=closest_point_naive(sim,points[start:start+20]);distances.extend(d)
        geom=model.geom(geom_name);mesh_id=int(geom.dataid[0]);start=int(model.mesh_vertadr[mesh_id]);count=int(model.mesh_vertnum[mesh_id])
        compiled=model.mesh_vert[start:start+count]@data.geom(geom_name).xmat.reshape(3,3).T+data.geom(geom_name).xpos
        compiled_source=trimesh.load(HERE/'assets'/material_map[geom_name]['file'],process=False) if geom_name in material_map else sim_full
        kd=cKDTree(compiled);compiled_error=float(kd.query(compiled_source.vertices)[0].max()*1000)
        item={'native_part':leaf,'native_bounds_mm':(native.bounds*1000).tolist(),'native_dimensions_mm':(native.extents*1000).tolist(),'native_to_stl_bounds_max_error_mm':bounds_error,'original_V5_rigid_placement_bounds_max_error_mm':source_error,'native_surface_samples':len(points),'native_to_stl_sampled_surface_max_error_mm':float(max(distances)*1000),'stl_to_compiled_world_vertices_max_error_mm':compiled_error,'simulation_geometry':geom_name,'native_faces':len(native.faces),'simulation_part_faces':len(sim.faces)}
        assert bounds_error<.05,item
        assert source_error<.05,item
        # STEP assets were meshed with 0.7 mm chord deflection; the fresh
        # Fusion mesh uses 0.02 mm. Compare within their declared tolerance.
        item['surface_tolerance_budget_mm']=.75
        assert item['native_to_stl_sampled_surface_max_error_mm']<.75,item
        assert compiled_error<.001,item
        report['parts'].append(item)
    moving=next(o for o in fresh['parts'] if '+moving_gripper:' in o['path'])
    T0=np.array(moving['transform_cm']).reshape(4,4);T0[:3,3]*=.01
    base_body=np.eye(4);base_body[:3,:3]=data.body('jaw').xmat.reshape(3,3);base_body[:3,3]=data.body('jaw').xpos
    report['native_to_mujoco_motion_checks']=[]
    for sample in fresh['pose_checks']:
        T=np.array(sample['moving_world_transform_cm']).reshape(4,4);T[:3,3]*=.01
        native_delta=T@np.linalg.inv(T0)
        data.qpos[model.jnt_qposadr[model.joint('gripper_moving').id]]=np.deg2rad(sample['reported_raw_angle_deg'])
        mujoco.mj_forward(model,data)
        pose=np.eye(4);pose[:3,:3]=data.body('jaw').xmat.reshape(3,3);pose[:3,3]=data.body('jaw').xpos
        sim_delta=pose@np.linalg.inv(base_body)
        e={'nominal_opening_pct':sample['nominal_opening_pct'],'translation_max_error_mm':float(np.max(np.abs(sim_delta[:3,3]-native_delta[:3,3]))*1000),'rotation_matrix_max_error':float(np.max(np.abs(sim_delta[:3,:3]-native_delta[:3,:3])))}
        assert e['translation_max_error_mm']<.001 and e['rotation_matrix_max_error']<1e-8,e
        report['native_to_mujoco_motion_checks'].append(e)
    report['status']='pass'
    report['finding']='No motor/jaw placement, scaling or duplicate-transform error found from original V5 to native assembly, STL and compiled MuJoCo. Current gripper rendering uses the Fusion STEP per-body material colors.'
    destination=HERE/'outputs/gripper_fusion_materials'
    destination.mkdir(parents=True,exist_ok=True)
    (destination/'import_audit.json').write_text(json.dumps(report,indent=2))
    print(json.dumps(report,indent=2))

if __name__=='__main__':main()
