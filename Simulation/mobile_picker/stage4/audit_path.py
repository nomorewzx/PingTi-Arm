"""Independent replay of every recorded robot joint interval, without orchard data."""
import argparse,json,time
from pathlib import Path
import numpy as np,trimesh,mujoco
from robot_safety import RobotSafety
HERE=Path(__file__).resolve().parent

def radius_proof(guard):
    maximum=0.;worst=None
    for p in guard.parts:
        vertices=trimesh.load(p['file'],process=False).vertices+np.array(p['offset']);radius=float(np.linalg.norm(vertices,axis=1).max());body=guard.m.body(p['body']).id
        while body:
            for j in range(int(guard.m.body_jntadr[body]),int(guard.m.body_jntadr[body]+guard.m.body_jntnum[body])):
                if j>=0 and guard.m.jnt_type[j]==mujoco.mjtJoint.mjJNT_HINGE:
                    bound=radius+float(np.linalg.norm(guard.m.jnt_pos[j]))
                    if bound>maximum:maximum=bound;worst={'part':p['name'],'joint':guard.m.joint(j).name}
            radius+=float(np.linalg.norm(guard.m.body_pos[body]));body=int(guard.m.body_parentid[body])
    assert maximum<2.5,(maximum,worst)
    return {'verified_max_single_shape_joint_radius_bound_m':maximum,'guard_coefficient_m_per_rad':2.5,'worst':worst,'method':'Triangle inequality over fixed link offsets plus maximum native-hull vertex radius; shared-ancestor joints cancel in relative geometry'}

def main(name, model_dir=HERE):
    out=model_dir/'outputs'/name;summary=json.loads((out/'summary.json').read_text());assert summary['finished'] and not summary['safety_fault']
    config_path=out/'source/config.json'
    if not config_path.exists():config_path=model_dir/'config.json'
    cfg=json.loads(config_path.read_text());data=json.loads((out/'safety_trace.json').read_text());names=data['joint_names'];refnames=data['reference_joint_names'];samples=data['samples'];guard=RobotSafety(model_dir);proof=radius_proof(guard)
    previous={**cfg['arm_stow_pose'],**{n:0. for n in names if n.startswith('wheel_')}};minimum=.15;cert_states=0;contact_states=0;t0=time.perf_counter()
    for i,sample in enumerate(samples):
        q=dict(zip(names,sample['q']));check=guard.state(q);minimum=min(minimum,check['minimum_clearance_m']);contact_states+=int(guard.d.ncon>0)
        assert check['clearance_satisfied'],(i,check)
        certificate=guard.segment(previous,q);assert certificate['safe'],(i,certificate)
        cert_states+=certificate['checked_states'];previous=q
        if i%2000==0:
            progress={'checked':i,'total':len(samples),'minimum_m':minimum};(out/'audit_progress.json').write_text(json.dumps(progress));print(json.dumps(progress),flush=True)
    timestamps=np.array([x['time'] for x in samples]);dt=np.diff(timestamps);assert np.allclose(dt,.005,atol=1e-10)
    reference=np.array([x['reference'] for x in samples]);actual=np.array([x['q'] for x in samples])
    rv=np.diff(reference,axis=0)/dt[:,None];ra=np.diff(rv,axis=0)/dt[1:,None]
    angular=[i for i,n in enumerate(refnames) if not n.startswith('lift_')]
    av=np.diff(actual[:,angular],axis=0)/dt[:,None]
    active=timestamps[:-1]>=1.
    active_max=float(np.abs(av[active]).max());initial_max=float(np.abs(av[~active]).max())
    maxv=float(np.abs(rv).max());maxa=float(np.abs(ra).max())
    assert maxv<=cfg['pose_transition_max_velocity_rad_s']+.0001,maxv
    assert maxa<=cfg['pose_transition_max_acceleration_rad_s2']+.005,maxa
    end_error=max(abs(previous[n]-cfg['arm_stow_pose'][n]) for n in refnames);assert end_error<.015
    result={'status':'pass','actual_states_replayed':len(samples),'actual_joint_intervals_certified':len(samples),'adaptive_query_states':cert_states,'physics_dt_s':.005,'minimum_actual_sample_clearance_m':minimum,'certified_interval_clearance_m':guard.margin,'guard_model_contact_states':contact_states,'maximum_reference_joint_speed_rad_s':maxv,'maximum_reference_joint_acceleration_rad_s2':maxa,'maximum_actual_sampled_arm_joint_speed_rad_s':float(np.abs(av).max()),'maximum_task_arm_joint_speed_rad_s':active_max,'maximum_initialization_arm_joint_speed_rad_s':initial_max,'initialization_window_s':[0,1],'initialization_scope':'First second is contact settling before commanded pose transitions. Raw video and geometry audit retain it; task-view videos exclude it.','final_stow_joint_error_rad_or_m':end_error,'sweep_bound_proof':proof,'pair_count':len(guard.pairs),'geometry_parts':len(guard.parts),'geometry_exclusions':guard.manifest['exclusions'],'duration_wall_s':time.perf_counter()-t0,'scope':'Per-native-solid enclosing convex hulls. Entire recorded 200 Hz joint path and joint-linear intervals checked, with explicit connected-joint exclusions. Not an exact STEP BRep or real-hardware certification.'}
    assert contact_states==0
    (out/'path_audit.json').write_text(json.dumps(result,indent=2));print(json.dumps(result,indent=2))

if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('name',nargs='?',default='checked_orchard_v3');main(p.parse_args().name)
