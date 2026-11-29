"""Build and check the 152 x 46 steer-drive module. All dimensions are millimetres."""
from dataclasses import dataclass
from itertools import combinations, product
from math import hypot, radians
from pathlib import Path
from tempfile import TemporaryDirectory
import sys

import matplotlib
matplotlib.use("Agg")
from matplotlib import font_manager, pyplot as plt
import trimesh
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.BRepPrimAPI import BRepPrimAPI_MakeRevol
from OCP.gp import gp_Ax1, gp_Dir, gp_Pnt

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT.parent / "wheeltec213"))
import design as jig
from build import add, box, cyl, cut, fuse, pattern, px, ring_xy, yc
from verify import bounds, test

@dataclass(frozen=True)
class Wheel152(jig.Dimensions):
    diameter: float = 152
    width: float = 46
    drive_extent: float = 29
    valve_extent: float = 23  # passive-side clearance including all wheel hardware
    jaw_length: float = 25
    jaw_insert: float = 10

    @property
    def crown(self):
        return self.diameter + 18

    @property
    def coupling(self):
        return self.bearing + self.pillow_half_width + 6.5

    @property
    def horn(self):
        return self.coupling + 17.5

    @property
    def shaft_left(self):
        return -60

    @property
    def shaft_right(self):
        return 75

D = Wheel152()
INNER = pattern(14, 6)
OUTER = pattern(28.5, 6)
POSTS = list(product((-29, 29), (-30, 30)))
MOUNT = list(product((-48, 48), repeat=2))
FORK = list(product((-17, 17), (-13, 13)))
CASE_HOLES = list(product((8.25, 32.65), (-10.25, 10.25)))
BLUE, GREEN, SILVER, DARK, GOLD = "#4886a3", "#4b9d92", "#a2b2bb", "#34464e", "#dd9c4b"

def buy(name, shape, color=SILVER):
    jig.purchased(name, shape, color)

def printed(name, shape, orientation):
    add(name, shape, "print", BLUE, orientation)

def metal(name, shape):
    add(name, shape, "machine", SILVER)

def z_holes(part, coords, z0, z1, radius):
    return cut(part, *(cyl(x,y,z0,radius,z1-z0) for x,y in coords))

def screw(name, x, y, head_base, head_radius, head_height, length, radius, upwards=True):
    # Distance 'length' is measured from under the head to the tip.
    if upwards:
        head = cyl(x,y,head_base,head_radius,head_height)
        stem = cyl(x,y,head_base+head_height,radius,length)
    else:
        head = cyl(x,y,head_base,head_radius,head_height)
        stem = cyl(x,y,head_base-length,radius,length)
    buy(name, fuse(head, stem), "#74878e")

def wheel():
    # This is an axisymmetric buying envelope. Its centre is not a supplier part drawing.
    z = D.axle
    profile = [(-19,42),(-23,52),(-23,66),(-20,72),(-14,76),
               (14,76),(20,72),(23,66),(23,52),(19,42)]
    section = jig.face([(0,y,z+r) for y,r in profile])
    tire = BRepPrimAPI_MakeRevol(section,gp_Ax1(gp_Pnt(0,0,z),gp_Dir(0,1,0))).Shape()
    buy("W01_152x46_tire_envelope", tire, DARK)
    rim = fuse(jig.tube(-19,38,42,37),jig.tube(-3,6,38,4),jig.tube(3,26,12,4))
    buy("W02_matching_8mm_drive_hub_envelope", rim, GOLD)
    buy("A01_8x135_live_axle", yc(0,D.shaft_left,z,4,D.shaft_right-D.shaft_left))

def drive_transmission():
    z = D.axle
    start = D.coupling
    end = D.horn
    hub = cut(yc(0,start,z,17,17.5),yc(0,start-1,z,4,20),
              box(-.5,.5,start-1,end-2.5,z-.5,z+18))
    # Cross bolt draws the two sides of the slit together. The socket head sits on a flat seat.
    y, h = start+8, z+11.7
    hub = cut(hub,px(-18,y,h,1.5,18),px(0,y,h,1.7,18),px(7,y,h,3.1,11))
    pinch = fuse(px(-5,y,h,1.5,12),px(7,y,h,2.75,3))
    buy("C01_M3x12_pinch",pinch)
    horn = cut(yc(0,end,z,10,2.8),yc(0,end-1,z,1.6,5))
    for i,(x,hh) in enumerate(pattern(7,4,45),1):
        h = z+hh
        hub = cut(hub,yc(x,start-1,h,1.65,20))
        horn = cut(horn,yc(x,end-1,h,1.5,5))
        buy(f"C2H_{i}_M3x20_button",fuse(yc(x,start-1.65,h,2.85,1.65),
                                          yc(x,start,h,1.5,20)))
    metal("M03_drive_8mm_split_hub",hub)
    buy("C03_3250_metal_horn",horn,GOLD)
    buy("C04_3250_horn_retainer",fuse(yc(0,end-2,z,2.8,2),yc(0,end,z,1.5,6)))
    body = fuse(box(-10,35.22,D.back-32,D.back,z-12.36,z+12.36),
                yc(0,end+2.8,z,2.95,2.2),yc(0,D.back,z,3,3.4))
    body = cut(body,yc(0,end+2.7,z,1.5,4))
    for i,(x,v) in enumerate(CASE_HOLES,1):
        body = cut(body,yc(x,D.back-2,z+v,1,3))
        buy(f"C2S_{i}_rear_fastener",fuse(yc(x,D.back-2,z+v,1,6),
                                           yc(x,D.back+4,z+v,2,1.8)))
    buy("C06_ST3250_case_reference",body,"#c17756")

def drive_mount():
    panel = cut(box(-36,43,D.back,D.back+8,D.axle-19,D.crown-12),
                yc(0,D.back-1,D.axle,4.1,10),
                box(11.5,26,D.back-1,D.back+9,D.axle-13,D.axle+13))
    inner,outer = D.bearing-11,D.bearing+11
    for i,(x,h) in enumerate(jig.stays(),1):
        panel = cut(panel,yc(x,D.back-1,h,2.75,10))
        spacer = cut(yc(x,outer,h,5,D.back-outer),yc(x,outer-1,h,2.65,D.back-outer+2))
        buy(f"C1_{i}_standoff",spacer)
        bolt = fuse(yc(x,inner-2.75,h,4.75,2.75),yc(x,inner,h,2.5,100),
                    yc(x,D.back+8,h,5,1),yc(x,D.back+9,h,4.65,5))
        buy(f"C2_{i}_M5x100",bolt)
    printed("P02_drive_servo_plate",case_mount(panel,D.back,8,drive=True),"y-")

def slot(x, y, z, thickness, r=1.2, travel=1.2):
    return fuse(cyl(x-travel,y,z,r,thickness),cyl(x+travel,y,z,r,thickness),
                box(x-travel,x+travel,y-r,y+r,z,z+thickness))

def case_mount(panel, z, thickness, drive=False):
    # The two X positions are nominal estimates. Slots allow measuring the actual backs.
    for x,y in CASE_HOLES:
        tools = [slot(x,y,z-1,thickness+2),slot(x,y,z+4,thickness-3,r=2.45)]
        for tool in tools:
            if drive:
                tool = jig.translate(jig.rotate(tool,(0,0,0),(1,0,0),-90),dz=D.axle)
            panel = cut(panel,tool)
    return panel

def lower():
    wheel()
    jig.pillow_and_fork()
    fork = jig.PARTS["P01_inverted_fork"][0]
    for x in (-5,5):
        fork = cut(fork,box(x-1.8,x+1.8,-34,-27,D.crown-1,D.crown+15))
    printed("P01_inverted_fork",fork,"z-")
    drive_transmission()
    drive_mount()

def bearing_and_plates():
    # From the ground: fork crown 170..184, rotor 184..191, RU42 191..203, frame 203..211.
    rotor = fuse(box(-32,32,-25,25,184,189),cyl(0,0,189,18.3,2))
    rotor = z_holes(rotor,FORK,183,190,2)  # tapped M4, nominal thread envelope
    rotor = z_holes(rotor,INNER,183,192,1.7)
    rotor = z_holes(rotor,INNER,183,187.2,3.1)
    metal("M01_fork_inner_ring_plate",rotor)
    for i,(x,y) in enumerate(INNER,1):
        screw(f"R1_{i}_M3x10_inner_lower",x,y,184.2,2.75,3,10,1.5)
    for i,(x,y) in enumerate(FORK,1):
        buy(f"R2_{i}_M4_washer",cut(cyl(x,y,169,4.5,1),cyl(x,y,168,2.15,3)))
        screw(f"R3_{i}_M4x20_crown",x,y,165,3.5,4,20,2)
    inner = z_holes(ring_xy(191,20.65,10,12),INNER,190,204,1.5)
    outer = z_holes(ring_xy(191,35,20.85,12),OUTER,190,204,1.7)
    outer = z_holes(outer,OUTER,190,194.3,3.25)
    buy("Y01_RU42_inner_ring_reference",inner,GREEN)
    buy("Y02_RU42_outer_ring_reference",outer,GREEN)
    fixed = cut(box(-56,56,-56,56,203,211),cyl(0,0,202,24,10))
    fixed = z_holes(fixed,OUTER,202,212,1.5)  # tapped M3
    fixed = z_holes(fixed,POSTS,202,212,2.2)
    fixed = z_holes(fixed,MOUNT,202,212,2.75)
    metal("M02_chassis_outer_ring_plate",fixed)
    for i,(x,y) in enumerate(OUTER,1):
        screw(f"F1_{i}_M3x14_outer_ring",x,y,191.3,2.75,3,14,1.5)

def steering():
    # A sliding square dog transmits yaw torque while leaving axial clearance.
    dog = fuse(cyl(0,0,203,18.3,4),box(-8.9,8.9,-8.9,8.9,207,220))
    dog = z_holes(dog,INNER,202,208,1.7)
    printed("P03_steer_dog",dog,"z+")
    for i,(x,y) in enumerate(INNER,1):
        screw(f"R4_{i}_M3x8_dog_button",x,y,207,2.85,1.65,8,1.5,False)
    socket = cut(cyl(0,0,211,15.5,18),box(-9.1,9.1,-9.1,9.1,210,222.5),
                 cyl(0,0,221.5,3.3,8.5))
    socket = z_holes(socket,pattern(7,4,45),222,230,1.65)
    socket = z_holes(socket,pattern(7,4,45),222,225.5,3.1)
    printed("P04_steer_socket",socket,"z-")
    horn = z_holes(ring_xy(229,10,1.6,2.8),pattern(7,4,45),228,233,1.5)
    buy("Y03_3215_horn_reference",horn,GOLD)
    for i,(x,y) in enumerate(pattern(7,4,45),1):
        screw(f"R5_{i}_M3x6_horn_button",x,y,223.85,2.85,1.65,6,1.5)
    buy("R6_3215_horn_retainer",fuse(cyl(0,0,227,2.8,2),cyl(0,0,229,1.5,6)))
    body = fuse(box(-10,35.22,-12.36,12.36,234,266),cyl(0,0,231.8,2.95,2.2),
                cyl(0,0,266,3,3.4))
    body = cut(body,cyl(0,0,231.7,1.5,4))
    for i,(x,y) in enumerate(CASE_HOLES,1):
        body = cut(body,cyl(x,y,264,1,3))
        screw(f"F2S_{i}_rear_fastener",x,y,270,2,1.8,6,1,False)
    buy("F02_STS3215_case_reference",body,"#c17756")
    bridge = cut(box(-37,39,-37,37,266,272),cyl(0,0,265,4.1,8),
                 box(11.5,26,-13,13,265,273))
    bridge = z_holes(bridge,POSTS,265,273,2.2)
    for x in (-15,-9):
        bridge = cut(bridge,box(x-1.5,x+1.5,19,26,265,273))
    printed("P05_3215_bridge",case_mount(bridge,266,6),"z+")
    for i,(x,y) in enumerate(POSTS,1):
        post = cut(cyl(x,y,211,4,55),cyl(x,y,210,2,57))
        buy(f"F3_{i}_M4x55_FF_post",post)
        screw(f"F4_{i}_M4x14_post_lower",x,y,199,3.5,4,14,2)
        screw(f"F5_{i}_M4x12_post_upper",x,y,272,3.5,4,12,2,False)
    # A removable reference deck shows the through-opening, bolts and real mating face.
    opening = fuse(box(-42,42,-38,38,210,224),box(-40,40,-40,40,210,224),
                   *(cyl(x,y,210,2,14) for x,y in product((-40,40),(-38,38))))
    deck = cut(box(-62,62,-62,62,211,223),opening)
    deck = z_holes(deck,MOUNT,210,224,2.75)
    add("F06_reference_12mm_chassis",deck,"ref","#d4b183")
    for i,(x,y) in enumerate(MOUNT,1):
        screw(f"F7_{i}_M5x30_chassis",x,y,198,4.25,5,30,2.5)
        buy(f"F8_{i}_washer_and_nut",cut(fuse(cyl(x,y,223,6,1),cyl(x,y,224,4.65,5)),
                                        cyl(x,y,222,2.5,9)))

def moving(name):
    return name.startswith(("W","A","B","C","P01","P02","P03","P04","M01","M03","Y01","Y03","R"))

def export_parts():
    (ROOT / "print").mkdir(exist_ok=True)
    (ROOT / "metal").mkdir(exist_ok=True)
    jig.write_step({k:v[0] for k,v in jig.PARTS.items()},ROOT/"module.step","152x46 orchard steer-drive module")
    meshes = {}
    with TemporaryDirectory() as tmp:
        for name,(shape,kind,color,orientation) in jig.PARTS.items():
            path = Path(tmp)/(name+".stl")
            mesh = jig.mesh_for(name,shape,path)
            meshes[name] = mesh.copy(),color
            if kind == "print":
                a = {"z+":0,"z-":180,"y-":90}[orientation]
                mesh.apply_transform(trimesh.transformations.rotation_matrix(radians(a),[1,0,0]))
                mesh.apply_translation(-mesh.bounds[0])
                out = ROOT/"print"/(name+".stl")
                mesh.export(out)
                exported = trimesh.load_mesh(out)
                assert exported.is_watertight and exported.is_volume and len(exported.split())==1,name
            elif kind == "machine":
                if name.startswith("M03"):
                    local = jig.rotate(jig.translate(shape,dy=-D.coupling,dz=-D.axle),
                                       (0,0,0),(1,0,0),90)
                else:
                    local = jig.translate(shape,dz=-bounds(shape)[2])
                jig.write_step({name:local},ROOT/"metal"/(name+".step"),name)
    return meshes

def render(meshes):
    for font in ("PingFang SC","Heiti SC","Noto Sans CJK SC"):
        if font in font_manager.get_font_names():
            plt.rcParams["font.family"] = font
            break
    fig,axes = plt.subplots(1,2,figsize=(11.6,6.2),layout="constrained")
    overview = {k:v for k,v in meshes.items() if not k.startswith(("F06","F7_","F8_"))}
    jig.project(axes[0],overview,[1,1.7,.85])
    visible = {k:v for k,v in overview.items() if not k.startswith(("F1_","F4_","F5_","F7_","F8_","R"))}
    offsets = {}
    for key in visible:
        dz = 0
        if key.startswith("M01"): dz=16
        if key.startswith(("Y01","Y02")): dz=34
        if key.startswith("M02"): dz=52
        if key.startswith("P03"): dz=76
        if key.startswith(("P04","Y03","F02","F2S_","P05","F3_")): dz=103
        offsets[key]=(0,0,dz)
    jig.project(axes[1],visible,[1.1,-1.65,.78],offsets)
    axes[0].set_title("完整舵轮 · 驱动侧",fontsize=16,color="#244657")
    axes[1].set_title("沿转向轴分解 · 绿色为 RU42",fontsize=16,color="#244657")
    fig.savefig(ROOT/"module.png",dpi=150,facecolor="white")
    plt.close(fig)

def drive_detail(meshes):
    fig,axes = plt.subplots(1,2,figsize=(11.4,4.3),layout="constrained")
    keep = ("A01","W01","W02","B01_","B02_","M03","C01_","C03_","C04_","C06_","C2H_")
    parts = {k:v for k,v in meshes.items() if k.startswith(keep)}
    shifts = {"B01":-25,"B02":24,"M03":61,"C01":61,"C03":95,"C04":87,"C06":130,"C2H":50}
    shifts = {k:(0,shifts.get(k[:3],0),0) for k in parts}
    jig.project(axes[0],parts,[1.45,1.0,.6],shifts)
    jig.project(axes[1],{k:v for k,v in meshes.items() if k.startswith(("M03","C01_","C03_","C2H_"))},
                [-.85,-1.65,.9],{k:(0,-10,0) for k in parts if k.startswith("C2H_")})
    axes[0].set_title("轮轴、两只 KP08 和驱动舵机",fontsize=14,color="#244657")
    axes[1].set_title("M03 开缝夹轴法兰 · 靠轮轴的一面",fontsize=14,color="#244657")
    fig.text(.50,.01,"四颗轴向螺钉连接舵盘，横向螺钉收紧 Ø8 轴孔。轮毂为接口包络示意。",ha="center",fontsize=10)
    fig.savefig(ROOT/"drive_detail.png",dpi=145,facecolor="white")
    plt.close(fig)

def verify():
    home = {k:(v[0],bounds(v[0])) for k,v in jig.PARTS.items()}
    test(home,combinations(home,2))
    rotating = [k for k in home if moving(k)]
    fixed = [k for k in home if not moving(k)]
    # Only recheck the parts that have overlapping height intervals.
    pairs = [(l,r) for l in rotating for r in fixed
             if min(home[l][1][5],home[r][1][5])-max(home[l][1][2],home[r][1][2])>1e-5]
    active = {l for l,r in pairs}
    for deg in range(-90,91,5):
        pose = dict(home)
        for n in active:
            shape = jig.rotate(home[n][0],(0,0,0),(0,0,1),deg)
            pose[n] = shape,bounds(shape)
        test(pose,pairs)
    env = fuse(yc(0,-23,76,76,46),yc(0,23,76,15,6))
    near = {}
    for k in home:
        if k.startswith(("P01","B","R2_","R3_","C2")):
            d = BRepExtrema_DistShapeShape(env,home[k][0])
            assert d.IsDone() and d.Value()>2,k
            near[k]=d.Value()
    drive_roll = fuse(yc(0,D.coupling-1.65,76,10,1.65), yc(0,D.coupling,76,18,17.5))
    drive_gap = {}
    for k in ("P01_inverted_fork","B02_KP08_R","P02_drive_servo_plate"):
        d = BRepExtrema_DistShapeShape(drive_roll,home[k][0])
        assert d.IsDone() and d.Value()>2,(k,d.Value())
        drive_gap[k]=d.Value()
    print("Continuous drive envelope clearances:",drive_gap)
    sweep = max(hypot(max(abs(home[k][1][0]),abs(home[k][1][3])),
                      max(abs(home[k][1][1]),abs(home[k][1][4]))) for k in rotating)
    for path in [ROOT/"module.step",*sorted((ROOT/"metal").glob("*.step"))]:
        reader = jig.STEPControl_Reader()
        assert reader.ReadFile(str(path)) == jig.base.IFSelect_RetDone and reader.TransferRoots()>0,path
    print(f"{len(home)} components. 37 yaw positions. Conservative sweep {sweep:.2f} mm. "
          f"Rolling clearance {min(near.values()):.2f} mm ({min(near,key=near.get)}). "
          f"Fork clearance {near['P01_inverted_fork']:.2f} mm. Sleeve length {D.back-D.bearing-11} mm.")

if __name__=="__main__":
    jig.D = D
    lower()
    bearing_and_plates()
    steering()
    meshes = export_parts()
    render(meshes)
    drive_detail(meshes)
    verify()
