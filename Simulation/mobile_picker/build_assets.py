"""Tessellate the user's V9 STEP; preserve CAD link geometry and recorded joints.

This is an offline asset conversion. It neither opens Fusion nor changes its files.
"""
from __future__ import annotations
import json
from collections import defaultdict
from pathlib import Path
import numpy as np
import trimesh

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
CAD = REPO / 'fusion/mobile_picker/integration'
SOURCE = CAD / 'exports/Mobile_Picker_Integrated_20261102_retracted.step'


def classify(name, bb):
    top = name.split('+')[0]
    if top.startswith('06_'):
        if '09_Plug' in name: return 'roll'
        leaf = name.split('+')[-1].split('/')[0].lower()
        if 'moving_gripper' in leaf: return 'jaw'
        if 'gripper_mount' in leaf or 'sts3215_gripper' in leaf: return 'roll'
        if 'wrist_roll' in leaf or leaf.startswith('wrist_link'): return 'wrist'
        if any(x in leaf for x in ['elbow_link','wrist_pitch','wrist_mount']): return 'elbow'
        if any(x in leaf for x in ['shoulder_link','elbow_pitch']): return 'shoulder'
        if any(x in leaf for x in ['base_yaw_link','shoulder_pitch']): return 'yaw'
        return 'arm_base'
    if top.startswith('03_'):
        width = max(bb[1][0]-bb[0][0], bb[1][1]-bb[0][1])
        if bb[0][2] > 565 or (width < 104 and bb[1][2] > 550): return 'lift_top'
        if width < 114 and bb[1][2] > 500: return 'lift_mid'
        return 'fixed'
    if top.startswith(('05_','07_','10_')): return 'lift_top'
    if top.startswith('08_'): return 'skip'  # simplified thread envelopes, no dynamics
    if top.startswith('14_'):
        return 'fixed' if '固定支撑' in name and not any(x in name for x in ['线','USB','电源','端子']) else 'skip'
    if top.startswith('01_'):
        c=(np.array(bb[0])+bb[1])/2
        if abs(c[0])>130 and c[2]<160 and max(np.ptp(np.array(bb),axis=0))>85:
            return 'wheel_%s_%s' % ('r' if c[0]>0 else 'l','f' if c[1]>0 else 'b')
    return 'fixed'


def palette(name):
    low = name.lower()
    if '镜头' in name or 'lens' in low: return 'black'
    if 'pcb' in low or 'rock5' in low: return 'green'
    if 'Plug相机' in name or 'Top相机头' in name: return 'teal'
    if 'STS3215' in name: return 'black'
    if '轮胎' in name or '绑带' in name: return 'rubber'
    if 'BD-AGV' in name: return 'battery'
    if '预留' in name: return 'purple'
    if '06_' in name: return 'arm'
    return 'metal'


def main():
    from OCP.STEPControl import STEPControl_Reader
    from OCP.StepShape import StepShape_ManifoldSolidBrep,StepShape_AdvancedBrepShapeRepresentation
    from OCP.TopExp import TopExp_Explorer
    from OCP.TopAbs import TopAbs_FACE, TopAbs_REVERSED,TopAbs_SOLID
    from OCP.TopoDS import TopoDS,TopoDS_Iterator
    from OCP.BRep import BRep_Tool
    from OCP.BRepMesh import BRepMesh_IncrementalMesh
    from OCP.TopLoc import TopLoc_Location
    from OCP.Bnd import Bnd_Box
    from OCP.BRepBndLib import BRepBndLib
    out=HERE/'assets';out.mkdir(exist_ok=True)
    reader=STEPControl_Reader()
    print('Reading V9 STEP',flush=True);reader.ReadFile(str(SOURCE));reader.TransferRoots()
    print('STEP transferred',flush=True)
    model=reader.StepModel()
    def named_shapes():
        reps=[]
        for i in range(1,model.NbEntities()+1):
            entity=model.Value(i)
            if isinstance(entity,StepShape_AdvancedBrepShapeRepresentation):
                names=[entity.ItemsValue(k).Name().ToCString() for k in range(1,entity.NbItems()+1) if isinstance(entity.ItemsValue(k),StepShape_ManifoldSolidBrep)]
                if names:reps.append(names)
        roots=[];it=TopoDS_Iterator(reader.OneShape())
        while it.More():roots.append(it.Value());it.Next()
        assert len(roots)==len(reps),(len(roots),len(reps))
        for root_shape,names in zip(roots,reps):
            children=[];it=TopoDS_Iterator(root_shape)
            while it.More():children.append(it.Value());it.Next()
            if len(names)==1:children=[root_shape]
            elif len(names)!=len(children):
                children=[];ex=TopExp_Explorer(root_shape,TopAbs_SOLID)
                while ex.More():children.append(ex.Current());ex.Next()
            print('CAD group',names[0].split('+')[0],len(names),'bodies',len(children),'shapes',flush=True)
            assert len(names)==len(children),(names[0],len(names),len(children))
            yield from zip(names,children)
    chunks=defaultdict(list);records=[];n=0
    for nm,shape in named_shapes():
            if shape.IsNull():continue
            box=Bnd_Box();BRepBndLib.Add_s(shape,box);v=box.Get();bb=[list(v[:3]),list(v[3:])]
            group=classify(nm,bb)
            if group=='skip' or max(np.ptp(np.array(bb),axis=0))<8:continue
            BRepMesh_IncrementalMesh(shape,0.7,False,0.35,True)
            vertices=[];faces=[];exp=TopExp_Explorer(shape,TopAbs_FACE)
            while exp.More():
                face=TopoDS.Face_s(exp.Current());loc=TopLoc_Location()
                tri=BRep_Tool.Triangulation_s(face,loc)
                if tri is not None:
                    off=len(vertices);tf=loc.Transformation()
                    for k in range(1,tri.NbNodes()+1):
                        p=tri.Node(k).Transformed(tf);vertices.append([p.X()/1000,p.Y()/1000,p.Z()/1000])
                    for k in range(1,tri.NbTriangles()+1):
                        a,b,c=tri.Triangle(k).Get()
                        if face.Orientation()==TopAbs_REVERSED:b,c=c,b
                        faces.append([off+a-1,off+b-1,off+c-1])
                exp.Next()
            if faces:
                mesh=trimesh.Trimesh(vertices,faces,process=False)
                chunks[(group,palette(nm))].append(mesh)
                records.append({'name':nm,'group':group,'bounds_mm':bb,'triangles':len(faces)})
            n+=1
            if n%30==0:print('Tessellated',n,flush=True)
    manifest=[]
    for (group,col),meshes in chunks.items():
        mesh=trimesh.util.concatenate(meshes)
        for index,start in enumerate(range(0,len(mesh.faces),150000)):
            part=mesh.submesh([np.arange(start,min(start+150000,len(mesh.faces)))],append=True)
            filename=f'{group}_{col}_{index}.stl';part.export(out/filename)
            manifest.append({'group':group,'color':col,'file':filename,'triangles':len(part.faces),'bounds_m':part.bounds.tolist()})
    (out/'cad_manifest.json').write_text(json.dumps({'source':str(SOURCE),'units':'m','parts':records,'meshes':manifest},ensure_ascii=False,indent=2))
    print('EXPORTED',len(records),'CAD bodies into',len(manifest),'meshes',flush=True)


if __name__=='__main__': main()
