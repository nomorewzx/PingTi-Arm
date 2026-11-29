"""WHEELTEC single steer-drive module, mm. Run from any directory.
X longitudinal, Y along the drive shaft (+Y motor), Z up. Z=0 is level ground.
"""
import sys
from pathlib import Path
from dataclasses import dataclass
from tempfile import TemporaryDirectory
from math import radians, hypot
from itertools import combinations

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT.parent / 'cad'))
import build as base
from build import box, cyl, yc, cut, fuse, rotate, add, PARTS, pattern, mesh_for
from verify import bounds, test
from render import project
from OCP.gp import gp_Trsf, gp_Vec, gp_Pnt, gp_Dir, gp_Ax1
from OCP.BRepBuilderAPI import (BRepBuilderAPI_Transform, BRepBuilderAPI_MakePolygon,
                               BRepBuilderAPI_MakeFace)
from OCP.BRepPrimAPI import BRepPrimAPI_MakeRevol, BRepPrimAPI_MakePrism
from OCP.STEPControl import STEPControl_Reader
from OCP.TopoDS import TopoDS_Compound
from OCP.BRep import BRep_Builder
from OCP.TopLoc import TopLoc_Location
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
import trimesh
import matplotlib.pyplot as plt

@dataclass(frozen=True)
class Dimensions:
    diameter: float = 213
    width: float = 54
    # From tread mid-plane to outermost point, positive distances on each side.
    # Provisional until measured on the inflated assembly; include clamp bolts/valve cap.
    drive_extent: float = 36
    valve_extent: float = 40
    pillow_height: float = 15
    pillow_half_width: float = 8   # incl. projecting locking ring, both sides reserved
    horn_to_servo_back: float = 37
    jaw_length: float = 34
    jaw_insert: float = 12
    rear_shift: float = 50
    @property
    def axle(self): return self.diameter / 2
    @property
    def bearing(self): return max(self.width/2, self.drive_extent, self.valve_extent) + 17
    @property
    def crown(self): return self.diameter + 14
    @property
    def lift(self): return self.crown + 14 - 220  # shift of the existing steering tower
    @property
    def coupling(self): return self.bearing + self.pillow_half_width + 4
    @property
    def flange(self): return self.coupling + self.jaw_length + 3
    @property
    def horn(self): return self.flange + 12 + 4.5
    @property
    def back(self): return self.horn + self.horn_to_servo_back
    @property
    def shaft_left(self): return -self.bearing - self.pillow_half_width - 2
    @property
    def shaft_right(self): return self.coupling + self.jaw_insert

D = Dimensions()
BLUE, ORANGE, STEEL = '#427898', '#e19a38', '#80929c'

def translate(s, dx=0, dy=0, dz=0):
    t = gp_Trsf()
    t.SetTranslation(gp_Vec(dx, dy, dz))
    return BRepBuilderAPI_Transform(s, t, True).Shape()

def face(vertices):
    p = BRepBuilderAPI_MakePolygon()
    for xyz in vertices:
        p.Add(gp_Pnt(*xyz))
    p.Close()
    return BRepBuilderAPI_MakeFace(p.Wire()).Face()

def tube(y, length, outer, inner):
    return cut(yc(0,y,D.axle,outer,length),yc(0,y-1,D.axle,inner,length+2))

def purchased(name, shape, color=STEEL):
    add(name,shape,'buy',color)

def wheel():
    r,w,z = D.axle,D.width/2,D.axle
    # Smooth representative casing; rim form, bore passage and hub are not factory CAD.
    profile=[(-w+6,.57*r),(-w,.70*r),(-w,.87*r),(-w+5,.96*r),
             (-w+12,r),(w-12,r),(w-5,.96*r),(w,.87*r),(w,.70*r),(w-6,.57*r)]
    section=face([(0,y,z+rad) for y,rad in profile])
    casing=BRepPrimAPI_MakeRevol(section,gp_Ax1(gp_Pnt(0,0,z),gp_Dir(0,1,0))).Shape()
    purchased('W01_pneumatic_tire_reference',casing,'#424c51')
    rim=tube(-w+6,2*(w-6),.57*r,.52*r)
    web=tube(-2,4,.54*r,4.1)
    purchased('W02_rim_reference',fuse(rim,web),'#b4bec1')
    purchased('W03_8mm_clamp_reference',fuse(tube(2,5,25,4),tube(7,D.drive_extent-7,12,4)),ORANGE)
    purchased('W04_valve_reference',yc(0,-D.valve_extent,z+.43*r,3.5,D.valve_extent-2),'#b4985c')
    purchased('A01_8mm_live_axle',yc(0,D.shaft_left,z,4,D.shaft_right-D.shaft_left))

def pillow_and_fork():
    z,b,c=D.axle,D.bearing,D.crown
    p=z+D.pillow_height
    crown=box(-36,36,-b-11,b+11,c,c+14)
    for x in [-17,17]:
        for y in [-13,13]:
            crown=cut(crown,cyl(x,y,c-1,2.25,16))
    for label,y in [('L',-b),('R',b)]:
        # Pad faces downward, central narrow web leaves wrench access above four feet.
        side_profile=[(-12,p+8),(12,p+8),(12,p+16),(35,p+35),(35,c+1),
                      (-35,c+1),(-35,p+35),(-12,p+16)]
        cheek=BRepPrimAPI_MakePrism(face([(x,y-11,h) for x,h in side_profile]),gp_Vec(0,22,0)).Shape()
        side=fuse(cheek,box(-34,34,y-11,y+11,p,p+9))
        foot=box(-27.5,27.5,y-6.5,y+6.5,p-5,p)
        boss=yc(0,y-6.5,z,14,13)
        unit=fuse(foot,boss,box(-12,12,y-6.5,y+6.5,z,p-4),
                  yc(0,y-D.pillow_half_width,z,7,2*D.pillow_half_width))
        unit=cut(unit,yc(0,y-12,z,4,24))
        for x in (-21,21):
            side=cut(side,cyl(x,y,p-1,2.25,12))
            unit=cut(unit,cyl(x,y,p-7,2.4,9))
            # Screw up through the metal foot; nut and washer on the printed pad.
            fastener=fuse(cyl(x,y,p-8,3.8,3),cyl(x,y,p-5,2,22),
                          cyl(x,y,p+9,4.5,1),cyl(x,y,p+10,4.1,5))
            purchased(f'B_{label}_{x}_M4_bolt',fastener)
        purchased('B0'+('1' if label=='L' else '2')+'_KP08_'+label,unit,'#91a0a5')
        if label=='R':
            for x,h in stays():
                side=cut(side,yc(x,y-12,h,2.75,24))
        crown=fuse(crown,side)
    add('P01_inverted_fork',crown,'print',BLUE,'z-')

def stays():
    return [(x,z) for x in (-24,24) for z in (D.axle+54,D.crown-22)]

def jaw_transmission():
    z,f,q=D.axle,D.flange,D.coupling
    # Flexible jaw envelope. The two shaft pockets stop before the spider.
    coupling=cut(yc(0,q,z,12.5,D.jaw_length),
                 yc(0,q-1,z,4,D.jaw_insert+1),yc(0,q+D.jaw_length-D.jaw_insert,z,2.5,D.jaw_insert+1))
    purchased('C01_8x5_jaw_coupling',coupling,ORANGE)
    stub_start=q+D.jaw_length-D.jaw_insert
    purchased('C02_5mm_stub',yc(0,stub_start,z,2.5,f+10-stub_start))

def drive(transmission=jaw_transmission):
    z,b,f=D.axle,D.bearing,D.flange
    transmission()
    flange=fuse(tube(f,10,5,2.5),tube(f+10,2,11,2.5))
    adapter=tube(f+12,4.5,11,3)
    for x,v in pattern(8,4,45):
        flange=cut(flange,yc(x,f+9,z+v,1.6,4))
        adapter=cut(adapter,yc(x,f+11,z+v,1.5,7))
    for x,v in pattern(7,4):
        adapter=cut(adapter,yc(x,f+11,z+v,1.6,7),yc(x,f+11,z+v,3,3.5))
    purchased('C03_5mm_steel_flange',flange)
    purchased('C04_horn_flange_adapter',adapter)
    horn=tube(D.horn,2.8,10,2)
    for x,v in pattern(7,4):
        horn=cut(horn,yc(x,D.horn-1,z+v,1.5,5))
    purchased('C05_3250_horn_reference',horn)
    add('C06_ST3250_body_reference',box(-10,35.22,D.back-32,D.back,z-12.36,z+12.36),'ref','#b8654b')
    panel=box(-36,43,D.back,D.back+8,z-19,D.crown-12)
    panel=cut(panel,yc(0,D.back-1,z,4.1,10),box(11.5,26,D.back-1,D.back+9,z-13,z+13))
    for i,(x,h) in enumerate(stays(),1):
        panel=cut(panel,yc(x,D.back-1,h,2.75,10))
        y0=b+11
        tube_len=D.back-y0
        purchased(f'C1{i}_standoff',cut(yc(x,y0,h,5,tube_len),yc(x,y0-1,h,2.65,tube_len+2)))
        # Shaft of the bolt, button head (inside) and nut on outside, conservative cylinders.
        inner=b-11
        bolt=fuse(yc(x,inner-2.75,h,4.75,2.75),yc(x,inner,h,2.5,D.back+16-inner),
                  yc(x,D.back+8,h,5,6))
        purchased(f'C2{i}_M5_stay_hardware',bolt)
    add('P02_drive_servo_plate',panel,'print',BLUE,'y+')

def steering():
    saved=PARTS.copy()
    PARTS.clear()
    base.steering()
    tower=PARTS.copy()
    PARTS.clear()
    PARTS.update(saved)
    for name,(shape,kind,color,orientation) in tower.items():
        if name.startswith('3250'): continue
        add(name,translate(shape,dz=D.lift),kind,color,orientation)

def tower_mount():
    under=225+D.lift
    top=under+12
    panel=cut(box(-46,46,-46,46,under,top),cyl(0,0,under-1,32,14))
    for x in (-32,32):
        for y in (-32,32):
            panel=cut(panel,cyl(x,y,under-1,2.75,14),cyl(x,y,under-1,7.5,8))
            # Rectangular cantilever bridge held between two nuts at each post.
            stud=cyl(x,y,under,2.5,145)
            for start,height in [(under+1,6),(253+D.lift,6),
                                 (350.5+D.lift-5,5),(357.5+D.lift,6)]:
                stud=fuse(stud,cyl(x,y,start,5.1,height))
            purchased(f'T_M5_post_{x}_{y}',stud)
    add('T_mounting_deck_section',panel,'ref','#c8ac85')
    for x in (-17,17):
        for y in (-13,13):
            screw=fuse(cyl(x,y,D.crown-9,2,30),cyl(x,y,D.crown-6,4.5,6),
                       cyl(x,y,D.crown+21,3.5,4))
            purchased(f'06_fastener_{x}_{y}',screw)

def assembly():
    PARTS.clear()
    wheel()
    pillow_and_fork()
    drive()
    steering()
    tower_mount()

def reference_chassis():
    module=PARTS.copy()
    PARTS.clear()
    base.chassis()
    cart=PARTS.copy()
    PARTS.clear()
    PARTS.update(module)
    shift=D.rear_shift
    # Lengthen only the middle of the deck; move the four rear holes with the rear assembly.
    deck=cut(box(-52,273+shift,-125,125,225+D.lift,237+D.lift),
             cyl(0,0,224+D.lift,32,14))
    for x in (-32,32):
        for y in (-32,32):
            deck=cut(deck,cyl(x,y,224+D.lift,2.75,14),cyl(x,y,224+D.lift,7.5,8))
    for x in (64,117):
        for y in (-36,36):
            deck=cut(deck,box(x-11,x+11,y-2.5,y+2.5,224+D.lift,238+D.lift))
    out={}
    for name,(s,*_) in cart.items():
        if name.startswith('M8_post'):
            x,y=map(int,name.split('_')[-2:])
            deck=cut(deck,cyl(x+shift,y,224+D.lift,4.5,14))
            s=cyl(x+shift,y,115,4,135+D.lift)
        elif name.startswith('deck_'):
            continue
        elif name.startswith('M5_tower'):
            continue  # modeled in module
        else:
            s=translate(s,dx=shift)
        out[name]=s
    out['deck']=deck
    return out

def write_step(parts, path, title):
    doc=base.TDocStd_Document(base.TCollection_ExtendedString('WHEELTEC'))
    base.XCAFApp_Application.GetApplication_s().NewDocument(base.TCollection_ExtendedString('MDTV-XCAF'),doc)
    tree=base.XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    shape=TopoDS_Compound()
    BRep_Builder().MakeCompound(shape)
    assy=tree.AddShape(shape,True)
    base.TDataStd_Name.Set_s(assy,base.TCollection_ExtendedString(title))
    for name,s in parts.items():
        label=tree.AddShape(s,False)
        base.TDataStd_Name.Set_s(label,base.TCollection_ExtendedString(name))
        tree.AddComponent(assy,label,TopLoc_Location())
    tree.UpdateAssemblies()
    writer=base.STEPCAFControl_Writer()
    writer.SetNameMode(True)
    assert writer.Transfer(doc,base.STEPControl_AsIs)
    assert writer.Write(str(path))==base.IFSelect_RetDone

def export(folder=ROOT, title='WHEELTEC 213 live axle steer-drive module', mesh_part=mesh_for):
    dest=folder/'stl'
    dest.mkdir(exist_ok=True)
    write_step({n:s for n,(s,*_) in PARTS.items()},folder/'module.step',title)
    meshes={}
    with TemporaryDirectory() as tmp:
        for name,(s,kind,col,ori) in PARTS.items():
            m=mesh_part(name,s,Path(tmp)/(name+'.stl'))
            meshes[name]=(m.copy(),col)
            if kind=='print':
                if ori in ('z-','y+','y-'):
                    angle={'z-':180,'y+':90,'y-':-90}[ori]
                    m.apply_transform(trimesh.transformations.rotation_matrix(radians(angle),[1,0,0]))
                m.apply_translation(-m.bounds[0])
                m.export(dest/(name+'.stl'))
    fig,axes=plt.subplots(1,2,figsize=(13,6.5),layout='constrained')
    project(axes[0],meshes,[1,-1.5,.65])
    # Exploded drive side; remove top tower from this view to enlarge axle and motor details.
    lower={n:m for n,m in meshes.items() if n.startswith(('W','A','B','C0','P'))}
    disp={n:(0,65,0) for n in lower if n.startswith('C0')}
    disp.update({n:(0,35,0) for n in lower if n.startswith('C01')})
    disp.update({'P01_inverted_fork':(0,0,65),'P02_drive_servo_plate':(0,100,0),
                 'B01_KP08_L':(0,-20,0),'B02_KP08_R':(0,15,0)})
    project(axes[1],lower,[-.90,1,.49],disp)
    for ax,title in zip(axes,('Assembled module','Drive-side exploded view')):
        ax.set_title(title,color='#26495a',fontsize=14)
    fig.savefig(folder/'module.png',dpi=135,facecolor='white')
    plt.close(fig)

def verify(folder=ROOT, check_valve=True):
    home={n:(s,bounds(s)) for n,(s,*_) in PARTS.items()}
    test(home,combinations(home,2))
    rotating={n for n in home if n.startswith(('W','A','B','P','C','06_','08','3215_horn'))}
    obstacles=reference_chassis()
    obstacles.update({n:s for n,(s,*_) in PARTS.items() if n.startswith(('07','09','3215_body','T_'))})
    fixed={n:(s,bounds(s)) for n,s in obstacles.items()}
    for deg in range(-90,91,5):
        yaw={}
        for n in rotating:
            s=rotate(home[n][0],(0,0,0),(0,0,1),deg)
            yaw[n]=s,bounds(s)
        test({**yaw,**fixed},((m,f) for m in yaw for f in fixed))
    # Valve can orbit the full axle. Check its continuously swept annulus against the fork and feet.
    if check_valve:
        valve_sweep=tube(-D.valve_extent,D.valve_extent-2,D.axle*.43+3.5,D.axle*.43-3.5)
        for n in ('P01_inverted_fork','B01_KP08_L','B02_KP08_R'):
            dist=BRepExtrema_DistShapeShape(valve_sweep,home[n][0])
            assert dist.IsDone() and dist.Value()>=5,(n,dist.Value())
    # A radial bound checks *all* relative swivel angles of front and rear.
    # Exclude steering tower stationary parts, include M5 projecting bolt ends.
    sweep=0
    for n in rotating:
        xmin,ymin,_,xmax,ymax,_=home[n][1]
        sweep=max(sweep,hypot(max(abs(xmin),abs(xmax)),max(abs(ymin),abs(ymax))))
    caster_radius=83  # 50 mm wheel radius + <=30 mm trail, <=19 mm half-width
    assert hypot(209+D.rear_shift,88)-caster_radius-sweep>8
    assert 164+D.rear_shift-sweep>10
    print(f'Conservative rotating XY radius {sweep:.1f} mm; rear caster disk clearance '
          f'{hypot(209+D.rear_shift,88)-caster_radius-sweep:.1f} mm.')
    reader=STEPControl_Reader()
    assert reader.ReadFile(str(folder/'module.step'))==base.IFSelect_RetDone and reader.TransferRoots()>0
    print(f'{len(home)} assembly components; 37 yaw poses; STEP imported.')
    print('Bearing centres ±',D.bearing,'shaft length',D.shaft_right-D.shaft_left,
          'spacers',D.back-D.bearing-11,'deck underside',225+D.lift)
if __name__=='__main__':
    assembly()
    export()
    verify()
