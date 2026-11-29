"""Millimetres. Origin on floor at the steering axis. X rearward, Y along axle, Z up.
Run with cadquery-ocp, numpy, trimesh, matplotlib. Generated files go beside this source.
"""
from pathlib import Path
from math import cos, sin, radians
from OCP.gp import gp_Pnt, gp_Dir, gp_Ax2, gp_Ax1, gp_Trsf, gp_Vec
from OCP.BRepPrimAPI import BRepPrimAPI_MakeBox, BRepPrimAPI_MakeCylinder, BRepPrimAPI_MakeCone
from OCP.BRepAlgoAPI import BRepAlgoAPI_Cut, BRepAlgoAPI_Fuse, BRepAlgoAPI_Common
from OCP.BRepBuilderAPI import BRepBuilderAPI_Transform
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.StlAPI import StlAPI_Writer
from OCP.XCAFApp import XCAFApp_Application
from OCP.TDocStd import TDocStd_Document
from OCP.TCollection import TCollection_ExtendedString
from OCP.XCAFDoc import XCAFDoc_DocumentTool
from OCP.TDataStd import TDataStd_Name
from OCP.STEPCAFControl import STEPCAFControl_Writer
from OCP.STEPControl import STEPControl_AsIs
from OCP.IFSelect import IFSelect_RetDone
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps
import numpy as np
import trimesh

ROOT = Path(__file__).resolve().parents[1]
PARTS = {}
def box(x0,x1,y0,y1,z0,z1):
    return BRepPrimAPI_MakeBox(gp_Pnt(x0,y0,z0),x1-x0,y1-y0,z1-z0).Shape()
def cyl(x,y,z,r,h,axis=(0,0,1)):
    return BRepPrimAPI_MakeCylinder(gp_Ax2(gp_Pnt(x,y,z),gp_Dir(*axis)),r,h).Shape()
def yc(x,y,z,r,h): return cyl(x,y,z,r,h,(0,1,0))
def px(x,y,z,r,h): return cyl(x,y,z,r,h,(1,0,0))
def cut(a,*bs):
    for b in bs: a=BRepAlgoAPI_Cut(a,b).Shape()
    return a
def fuse(a,*bs):
    for b in bs: a=BRepAlgoAPI_Fuse(a,b).Shape()
    return a
def rotate(s,point,axis,angle):
    t=gp_Trsf()
    t.SetRotation(gp_Ax1(gp_Pnt(*point),gp_Dir(*axis)),radians(angle))
    return BRepBuilderAPI_Transform(s,t,True).Shape()
def ring_xy(z,r,ri,h): return cut(cyl(0,0,z,r,h),cyl(0,0,z-1,ri,h+2))
def ring_y(y,r,ri,h): return cut(yc(0,y,100,r,h),yc(0,y-1,100,ri,h+2))
def pattern(r,n,angle=0):
    return [(r*cos(radians(i*360/n+angle)),r*sin(radians(i*360/n+angle))) for i in range(n)]
def add(name,s,kind,color,orientation=None):
    assert BRepCheck_Analyzer(s).IsValid(),name
    PARTS[name]=(s,kind,color,orientation)
def tire_key(y0,y1,w,r):
    return box(-w/2,w/2,y0,y1,179,100+r)
def radial_keys(s,y0,y1,width,radius,operation):
    for a in range(0,360,45):
        s=operation(s,rotate(tire_key(y0,y1,width,radius),(0,0,100),(0,1,0),a))
    return s

def wheel():
    tire=radial_keys(ring_y(-16,100,84,32),-17,17,12.6,90.3,cut)
    for a in range(0,360,15):
        tread=box(-2,2,-17,17,198.3,202)
        tire=cut(tire,rotate(tread,(0,0,100),(0,1,0),a))
    add('01_tire_TPU',tire,'print','#424b51','y+')
    rim=radial_keys(yc(0,0,100,83.75,16),0,16,12,90,fuse)
    rim=fuse(rim,yc(0,16,100,90,2))
    rim=cut(rim,yc(0,-1,100,12,21),yc(0,10,100,14.1,9))
    for x,z in pattern(55,8):
        rim=cut(rim,yc(x,-1,100+z,13,21))
    for r,n,ang in [(70,4,0),(32,4,45)]:
        for x,z in pattern(r,n,ang): rim=cut(rim,yc(x,-1,100+z,2.25,21))
    add('02_rim_R',rim,'print','#289a88','y-')
    add('02_rim_L',rotate(rim,(0,0,100),(1,0,0),180),'repeat','#289a88','y+')
    cup=yc(0,32,100,39,4)
    for x,z in pattern(32,4,45):
        cup=fuse(cup,yc(x,18,100+z,6,15))
        cup=cut(cup,yc(x,17,100+z,2.25,20),BRepPrimAPI_MakeCone(gp_Ax2(gp_Pnt(x,34.15,100+z),gp_Dir(0,1,0)),2.25,4.10,1.85).Shape())
    cup=cut(cup,yc(0,31,100,4.5,6))
    for x,z in pattern(7,4): cup=cut(cup,yc(x,31,100+z,1.65,6))
    add('03_drive_cup',cup,'print','#e3a549','y-')
    for name,y in [('L',-18),('R',10)]:
        add('6001_'+name,ring_y(y,14,6,8),'buy','#527689')
    add('inner_race_spacer_20',ring_y(-10,8,6.05,20),'buy','#a0a9a9')
    add('left_axle_spacer_14',ring_y(-32,8,6.05,14),'buy','#a0a9a9')
    add('head_spacer_2',ring_y(18,8,6.05,2),'buy','#a0a9a9')
    add('M12_axle_envelope',fuse(yc(0,-65,100,6,85),yc(0,20,100,10.4,7.5)),'buy','#596570')

def fork():
    # Inverted U, detachable motor side. Print flat on top face.
    a=fuse(box(-38,38,-52,62,208,220),box(-32,32,-52,-32,78,210),
           box(-38,38,51,62,170,210))
    a=cut(a,yc(0,-53,100,6.15,23))
    for x in [-17,17]:
        for y in [-13,13]: a=cut(a,cyl(x,y,207,2.25,15))
    for x in [-28,28]:
        for z in [180,197]: a=cut(a,yc(x,50,z,2.75,14))
    add('04_fork',a,'print','#337693','z-')
    cheek=box(-40,44,73,81,82,220)
    for x in [-28,28]:
        for z in [180,197]: cheek=cut(cheek,yc(x,72,z,2.75,10))
    cheek=cut(cheek,yc(0,72,100,4.1,10),box(11.5,26,72,82,87,113))
    add('05_drive_backplate',cheek,'print','#337693','y+')

def steering():
    a=fuse(cyl(0,0,220,28,7),cyl(0,0,227,9.90,62),box(-6.85,6.85,-6.85,6.85,289,301))
    for x in [-17,17]:
        for y in [-13,13]: a=cut(a,cyl(x,y,219,2.25,9))
    add('06_kingpin',a,'print','#e1a44c','z+')
    seat=cut(box(-42,42,-42,42,237,243),cyl(0,0,236,11.0,8))
    for x in [-32,32]:
        for y in [-32,32]: seat=cut(seat,cyl(x,y,236,2.75,8))
    add('07a_thrust_seat',seat,'print','#497e97','z+')
    case=fuse(box(-42,42,-42,42,243,253),cyl(0,0,243,27,34))
    case=cut(case,cyl(0,0,236,17.6,42),cyl(0,0,242,21.1,13),cyl(0,0,265,21.1,13))
    for x in [-32,32]:
        for y in [-32,32]: case=cut(case,cyl(x,y,242,2.75,12))
    add('07_yaw_housing',case,'print','#497e97','z+')
    add('51104_thrust_stack',ring_xy(227,17.5,10,10),'buy','#7f909c')
    for z in [243,265]: add('6004_'+str(z),ring_xy(z,21,10,12),'buy','#7f909c')
    add('20mm_inner_race_shim',ring_xy(277,12.5,10.05,1),'buy','#7f909c')
    add('20mm_split_collar',ring_xy(278.5,18,10,10),'buy','#667a84')
    cap=fuse(cyl(0,0,289.5,12,13),cyl(0,0,302,24,7.5))
    cap=cut(cap,box(-7.1,7.1,-7.1,7.1,288,301.8),cyl(0,0,305.5,14.5,5))
    disk=cut(cyl(0,0,309.5,24,4),cyl(0,0,308,4.5,7))
    for x,y in pattern(7,4): disk=cut(disk,cyl(x,y,308,1.65,7))
    for x,y in pattern(19,4,45):
        cap=cut(cap,cyl(x,y,301,1.70,10))
        disk=cut(disk,cyl(x,y,309,1.70,6))
    add('08_steer_socket',cap,'print','#e1a44c','z-')
    add('08a_steer_horn_disk',disk,'print','#e1a44c','z+')
    bridge=cut(box(-42,44,-42,42,350.5,357.5),cyl(0,0,349.5,4.1,9),box(11.5,26,-13,13,349,359))
    for x in [-32,32]:
        for y in [-32,32]: bridge=cut(bridge,cyl(x,y,349.5,2.75,10))
    add('09_steer_backplate',bridge,'print','#497e97','z+')
    # Approximate servo bodies only; measured stack sets actual backplate positions.
    for name,vertical in [('3250',False),('3215',True)]:
        horn=cut(cyl(0,0,313.5,10,2.8),cyl(0,0,313,2,4)) if vertical else cut(yc(0,36,100,10,2.8),yc(0,35,100,2,5))
        for u,v in pattern(7,4):
            hole=cyl(u,v,313,1.5,4) if vertical else yc(u,35,100+v,1.5,5)
            horn=cut(horn,hole)
        add(name+'_horn_reference',horn,'ref','#ababab')
    add('3250_body_reference',box(-10,35.22,41,73,87.64,112.36),'ref','#b56850')
    add('3215_body_reference',box(-10,35.2,-12.35,12.35,318.5,350.5),'ref','#b56850')

def chassis():
    deck=cut(box(-52,273,-125,125,225,237),cyl(0,0,224,32,14))
    for x in [-32,32]:
        for y in [-32,32]:
            deck=cut(deck,cyl(x,y,224,2.75,14),cyl(x,y,224,7.5,8))
            add(f'M5_tower_{x}_{y}',cyl(x,y,225,2.5,145),'buy','#737c85')
    rear=box(164,254,-125,125,125,137)
    for x in [174,244]:
        for y in [-47,47]:
            deck=cut(deck,cyl(x,y,224,4.5,14))
            rear=cut(rear,cyl(x,y,124,4.5,14))
            add(f'M8_post_{x}_{y}',cyl(x,y,115,4,135),'buy','#737c85')
    for x in [64,117]:
        for y in [-36,36]: deck=cut(deck,box(x-11,x+11,y-2.5,y+2.5,224,238))
    add('deck_12mm',deck,'wood','#caa97d')
    add('rear_crossbar_12mm',rear,'wood','#caa97d')
    for y in [-88,88]:
        # Swivel pivot at x=209; representative wheel trails by 27 mm.
        caster=fuse(yc(236,y-15,50,50,30),box(202,241,y-19,y-15,45,105),
                    box(202,241,y+15,y+19,45,105),box(196,242,y-19,y+19,102,109),
                    cyl(209,y,109,12,13),box(179,239,y-30,y+30,122,125))
        add('rear_caster_ref_'+str(y),caster,'ref','#6e7980')

def gauges():
    # Single coupon, independent of assembly coordinates.
    a=box(0,98,0,50,0,8)
    for x,y,r in [(25,25,21.1),(65,18,14.1),(88,9,6.15),(88,34,2.25)]:
        a=cut(a,cyl(x,y,-1,r,10))
    a=cut(a,box(58,72.2,35,49.2,-1,9))
    add('00_fit_coupon',a,'gauge','#999999','z+')
    a=fuse(cyl(0,0,0,13,3),cyl(0,0,3,9.9,10),box(-6.85,6.85,-6.85,6.85,13,21))
    add('00_pin_coupon',a,'gauge','#999999','z+')
    bushing=fuse(cyl(0,0,0,7,1.2),cyl(0,0,1.2,4.05,1.4))
    add('00_pattern_centring_bush',cut(bushing,cyl(0,0,-1,3.075,5)),'gauge','#999999','z+')
    # A printable transfer template to capture the four actual rear screw centres.
    a=cut(box(-12,37,-16,16,0,1.4),cyl(0,0,-1,4.1,4),box(11.5,26,-13,13,-1,3))
    add('00_rear_pattern_blank',a,'gauge','#999999','z+')

def mesh_for(name,shape,path):
    BRepMesh_IncrementalMesh(shape,.12,False,.14,True).Perform()
    wr=StlAPI_Writer()
    wr.ASCIIMode=False
    assert wr.Write(shape,str(path)),name
    mesh=trimesh.load_mesh(path)
    assert mesh.is_watertight and mesh.volume>0 and len(mesh.split())==1,name
    return mesh

def save():
    (ROOT / 'stl').mkdir(exist_ok=True)
    (ROOT / 'drawings').mkdir(exist_ok=True)
    doc=TDocStd_Document(TCollection_ExtendedString('assembly'))
    XCAFApp_Application.GetApplication_s().NewDocument(TCollection_ExtendedString('MDTV-XCAF'),doc)
    st=XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    import tempfile
    from render import render_sheet, drill_templates
    from OCP.TopoDS import TopoDS_Compound
    from OCP.BRep import BRep_Builder
    from OCP.TopLoc import TopLoc_Location
    asm=TopoDS_Compound()
    BRep_Builder().MakeCompound(asm)
    assembly=st.AddShape(asm, True)
    TDataStd_Name.Set_s(assembly,TCollection_ExtendedString('Compact swerve test rig v1'))
    meshes={}
    with tempfile.TemporaryDirectory() as tmp:
        for name,(s,kind,color,ori) in PARTS.items():
            mesh=mesh_for(name,s,Path(tmp)/(name+'.stl'))
            if kind!='gauge':
                meshes[name]=(mesh.copy(),color)
                label=st.AddShape(s,False)
                TDataStd_Name.Set_s(label,TCollection_ExtendedString(name))
                st.AddComponent(assembly,label,TopLoc_Location())
            if kind in ['print','gauge']:
                if ori in ['y+','y-']:
                    mesh.apply_transform(trimesh.transformations.rotation_matrix(
                        radians(90 if ori=='y+' else -90),[1,0,0]))
                if ori=='z-': mesh.apply_transform(trimesh.transformations.rotation_matrix(radians(180),[1,0,0]))
                mesh.apply_translation(-mesh.bounds[0])
                mesh.export(ROOT/'stl'/(name+'.stl'))
        st.UpdateAssemblies()
        writer=STEPCAFControl_Writer()
        writer.SetNameMode(True)
        assert writer.Transfer(doc,STEPControl_AsIs)
        assert writer.Write(str(ROOT/'cad'/'assembly.step'))==IFSelect_RetDone
        render_sheet(meshes,ROOT/'drawings'/'assembly.png')
        drill_templates(ROOT/'drawings')
    print('Validated solids / meshes:',len(PARTS))
if __name__=='__main__':
    wheel(); fork(); steering(); chassis(); gauges(); save()
