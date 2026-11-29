"""Build the single-wheel test module with the supplier's two native solids, in mm."""
from math import atan2, degrees, dist, hypot, isclose
from pathlib import Path
import sys

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT.parent / "wheeltec213"))
import design as jig
from OCP.BRepAdaptor import BRepAdaptor_Surface
from OCP.GeomAbs import GeomAbs_Cylinder
from OCP.TopExp import TopExp_Explorer
from OCP.TopAbs import TopAbs_FACE
from OCP.TopoDS import TopoDS
from matplotlib.patches import Circle
from verify import bounds, interference
from render import drill_templates


class SolidWheelDimensions(jig.Dimensions):
    @property
    def flange(self):
        # The existing Ø10 outer boss enters the stepped coupling directly.
        return self.coupling + self.jaw_length - self.jaw_insert

    @property
    def crown(self):
        # Keep mud/branch clearance even at the lowest of the four kingpin fasteners.
        return self.diameter + 22


def read_step(name):
    reader = jig.STEPControl_Reader()
    assert reader.ReadFile(str(ROOT / "vendor" / name)) == jig.base.IFSelect_RetDone
    assert reader.TransferRoots() == 1
    return reader.OneShape()


def bolt_holes(shape):
    """Return the X,Z centres of the Ø5.2 through holes parallel to the axle."""
    found = []
    faces = TopExp_Explorer(shape, TopAbs_FACE)
    while faces.More():
        surface = BRepAdaptor_Surface(TopoDS.Face_s(faces.Current()))
        if surface.GetType() == GeomAbs_Cylinder:
            cylinder = surface.Cylinder()
            axis = cylinder.Axis()
            if isclose(cylinder.Radius(), 2.6, abs_tol=0.001) and abs(axis.Direction().Y()) > 0.9999:
                point = axis.Location()
                found.append((point.X(), point.Z()))
        faces.Next()
    return found


def angle_of_outer_triplet(centres):
    return max(degrees(atan2(z, x)) for x, z in centres if abs(hypot(x, z) - 23.75) < 0.01)

def draw_interface(holes):
    fig, ax = jig.plt.subplots(figsize=(6.8, 4.2), layout="constrained")
    ax.set_aspect("equal")
    ax.axis("off")
    ax.set(xlim=(-58, 110), ylim=(-57, 57))
    for radius, style, color in [(50, "--", "#b7c1c5"), (28.4, "-", "#d08935"),
                                 (23.75, ":", "#d08935"), (22.5, ":", "#287389"),
                                 (13, "--", "#879699"), (4, "-", "#3a4145")]:
        ax.add_patch(Circle((0, 0), radius, fill=False, linestyle=style, edgecolor=color))
    for x, z in holes:
        diameter = round(2*hypot(x, z), 2)
        color = {45: "#287389", 47.5: "#d08935", 100: "#c6ced1"}[diameter]
        ax.add_patch(Circle((x,z), 2.6, facecolor=color, linewidth=0))
    for y, label, color in [(26,"3 holes on PCD 45","#287389"), (16,"3 holes on PCD 47.5","#b77a31"),
                            (6,"6 spare on PCD 100","#778589"), (-9,"Hub bore  Ø8","#3a4145"),
                            (-19,"Wheel opening  Ø26","#778589"), (-33,"All bolt holes  Ø5.2","#3a4145")]:
        ax.text(55, y, label, color=color, fontsize=10, va="center")
    ax.set_title("Wheel and clamp / matching hole centres (mm)", loc="left", fontsize=13)
    fig.savefig(ROOT/"wheel_interface.png", dpi=160, facecolor="white")
    jig.plt.close(fig)


def install_wheel():
    raw = read_step("wheel_217.stp")
    clamp = read_step("clamp_8mm.stp")
    x0, y0, z0, x1, y1, z1 = bounds(raw)
    assert abs((x1-x0) - 217) < .001 and abs((z1-z0) - 217) < .001
    assert abs((y1-y0) - 48) < .001
    wheel = jig.translate(raw, dx=-(x1+x0)/2, dy=-(y1+y0)/2, dz=-(z1+z0)/2)
    clamp = jig.rotate(clamp, (0,0,0), (1,0,0), -90)
    wh, ch = bolt_holes(wheel), bolt_holes(clamp)
    assert len(wh) == 12 and len(ch) == 6
    assert sorted(round(2*hypot(x,z), 2) for x,z in wh) == [45.0]*3 + [47.5]*3 + [100.0]*6
    assert sorted(round(2*hypot(x,z), 2) for x,z in ch) == [45.0]*3 + [47.5]*3
    draw_interface(wh)
    rotation = angle_of_outer_triplet(ch) - angle_of_outer_triplet(wh)
    clamp = jig.rotate(clamp, (0,0,0), (0,1,0), rotation)
    matches = [min(dist(c, w) for w in wh) for c in bolt_holes(clamp)]
    assert max(matches) < .01, matches
    print(f"Largest of six bolt-centre mismatches: {max(matches):.5f} mm", flush=True)
    z = jig.D.axle
    wheel = jig.translate(wheel, dz=z)
    # Factory wheel web is at y=-3..+2 relative to the tread mid-plane.
    clamp = jig.translate(clamp, dy=2, dz=z)
    shaft = jig.yc(0, jig.D.shaft_left, z, 4, jig.D.shaft_right-jig.D.shaft_left)
    assert interference(clamp, wheel) < .02 and interference(clamp, shaft) < .02
    jig.purchased("W01_honeycomb_wheel_supplier", wheel, "#434c51")
    jig.purchased("W02_split_hub_supplier", clamp, jig.ORANGE)
    jig.purchased("A01_8mm_live_axle", shaft)
    # Ø5 through bolts, with head on flange, washer and locking nut on web reverse.
    for i, (x, h) in enumerate(bolt_holes(clamp), 1):
        hardware = jig.fuse(jig.yc(x,-10,h,2.5,18), jig.yc(x,8,h,4.25,5),
                            jig.yc(x,-4,h,5,1), jig.yc(x,-9,h,4.62,5))
        jig.purchased(f"W03_M5x18_{i}", hardware)

def rigid_transmission():
    d = jig.D
    start = d.coupling
    centre = d.axle
    mid = start + d.jaw_length / 2
    sleeve = jig.cut(jig.yc(0,start,centre,10,d.jaw_length),
                     jig.yc(0,start-1,centre,4,mid-start+1),
                     jig.yc(0,mid,centre,5,mid-start+1))
    jig.purchased("C01_8x10_clamping_coupling", sleeve, jig.ORANGE)


def check_roll_envelope():
    # Enclose the entire rotating tread at every roll angle with its outer cylinder.
    # The projecting neck has Ø30 and extends to y=28.4; all six bolts are within ±24.
    envelope = jig.fuse(jig.yc(0,-24,jig.D.axle,108.5,48), jig.yc(0,24,jig.D.axle,15.1,4.4))
    obstacles = [name for name in jig.PARTS if name.startswith(("P01","B","06_fastener","C2"))]
    distances = {}
    for name in obstacles:
        shape = jig.PARTS[name][0]
        check = jig.BRepExtrema_DistShapeShape(envelope, shape)
        assert check.IsDone() and check.Value() > 4, (name, check.Value())
        distances[name] = check.Value()
    print(f"Roll envelope to fork: {distances['P01_inverted_fork']:.2f} mm; "
          f"minimum including hardware: {min(distances.values()):.2f} mm", flush=True)

def presentation_mesh(name, shape, path):
    if name != "W01_honeycomb_wheel_supplier":
        return jig.mesh_for(name, shape, path)
    # The native B-rep is used unchanged for STEP, fits and collision tests. This
    # transient triangulation is only for the figure; the purchased tire is not printed.
    jig.base.BRepMesh_IncrementalMesh(shape, .12, False, .14, True).Perform()
    writer = jig.base.StlAPI_Writer()
    writer.ASCIIMode = False
    assert writer.Write(shape, str(path))
    return jig.trimesh.load_mesh(path)


def build():
    jig.D = SolidWheelDimensions(diameter=217, width=48, drive_extent=29, valve_extent=24,
                                 jaw_length=25, jaw_insert=10, rear_shift=20)
    jig.PARTS.clear()
    install_wheel()
    jig.pillow_and_fork()
    jig.drive(transmission=rigid_transmission)
    jig.steering()
    jig.tower_mount()
    check_roll_envelope()
    jig.export(ROOT, "WHEELTEC 217 honeycomb steer-drive module", presentation_mesh)
    jig.verify(ROOT, check_valve=False)
    cart = {n:s for n,(s,*_) in jig.PARTS.items() if n != "T_mounting_deck_section"}
    cart.update(jig.reference_chassis())
    path = ROOT / "test_cart.step"
    jig.test({n:(s,bounds(s)) for n,s in cart.items()}, jig.combinations(cart, 2))
    jig.write_step(cart, path, "345 x 250 three-wheel load test cart")
    reader = jig.STEPControl_Reader()
    assert reader.ReadFile(str(path)) == jig.base.IFSelect_RetDone and reader.TransferRoots() > 0
    drill_templates(ROOT, rear_shift=jig.D.rear_shift)


if __name__ == "__main__":
    build()
