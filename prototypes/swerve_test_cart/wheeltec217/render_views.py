"""Render the delivered cart STEP and its vertical steering-axis section."""
from pathlib import Path
from tempfile import TemporaryDirectory
import sys
from collections import defaultdict

import numpy as np
import trimesh
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.patches import Polygon
from OCP.BRepMesh import BRepMesh_IncrementalMesh
from OCP.IFSelect import IFSelect_RetDone
from OCP.STEPCAFControl import STEPCAFControl_Reader
from OCP.StlAPI import StlAPI_Writer
from OCP.TCollection import TCollection_ExtendedString
from OCP.TDataStd import TDataStd_Name
from OCP.TDF import TDF_Label, TDF_LabelSequence
from OCP.TDocStd import TDocStd_Document
from OCP.XCAFDoc import XCAFDoc_DocumentTool

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT.parent / "cad"))
from render import project

INK = "#213847"
BLUE = "#477995"
TEAL = "#168779"
WOOD = "#d7af77"


def color(name):
    for prefixes, shade in [
        (("deck", "rear_crossbar"), WOOD), (("W01",), "#3f4a50"),
        (("rear_caster",), "#677a82"), (("P0", "09_", "07_yaw"), BLUE),
        (("51104",), TEAL), (("07a",), "#77b7ac"), (("06_kingpin",), "#dbab58"),
        (("W02", "C01", "08"), "#d5953d"), (("3215_body", "C06"), "#ca7858"),
    ]:
        if name.startswith(prefixes):
            return shade
    return "#a1b1ba"


def step_shapes(path):
    reader = STEPCAFControl_Reader()
    assert reader.ReadFile(str(path)) == IFSelect_RetDone
    doc = TDocStd_Document(TCollection_ExtendedString("cart"))
    assert reader.Transfer(doc)
    tree = XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    roots = TDF_LabelSequence()
    tree.GetFreeShapes(roots)
    parts = TDF_LabelSequence()
    tree.GetComponents_s(roots.Value(1), parts)
    shapes = {}
    for i in range(1, parts.Length() + 1):
        label = parts.Value(i)
        ref = TDF_Label()
        tree.GetReferredShape_s(label, ref)
        attr = TDataStd_Name()
        assert ref.FindAttribute(TDataStd_Name.GetID_s(), attr)
        shapes[attr.Get().ToExtString()] = tree.GetShape_s(label)
    return shapes


def read_meshes(path=ROOT / "test_cart.step"):
    meshes = {}
    with TemporaryDirectory() as tmp:
        for name, shape in step_shapes(path).items():
            BRepMesh_IncrementalMesh(shape, .12, False, .14, True).Perform()
            writer = StlAPI_Writer()
            writer.ASCIIMode = False
            path = Path(tmp) / (name + ".stl")
            assert writer.Write(shape, str(path))
            meshes[name] = (trimesh.load_mesh(path), color(name))
    return meshes


def overview(meshes, out=ROOT / "test_cart_views.png", fixed=False):
    fig, axes = plt.subplots(1, 2, figsize=(11, 5.1))
    fig.subplots_adjust(top=.89, left=.02, right=.98, bottom=.07, wspace=.04)
    front = "车头侧视｜Ø217 固定驱动轮" if fixed else "车头侧视｜Ø217 主动舵轮"
    for ax, eye, label in zip(axes, ([-1,-1.7,.83], [1.55,1.15,.60]),
                              (front, "车尾侧视｜两只 Ø100 万向脚轮")):
        project(ax, meshes, eye)
        ax.set_title(label, fontsize=14, color=INK, pad=7)
    fig.text(.50, .018, "试验甲板 345 × 250 mm     ·     前轮中心至后脚轮转轴的纵向距离 229 mm",
             ha="center", fontsize=10, color=INK)
    fig.savefig(out, dpi=165, facecolor="white")
    plt.close(fig)


def section_loops(segments):
    vertices = segments.reshape(-1,3)
    ids, inverse = trimesh.grouping.unique_rows(vertices, digits=6)
    points = vertices[ids]
    neighbours = defaultdict(set)
    for a, b in inverse.reshape(-1,2):
        if a != b:
            neighbours[a].add(b)
            neighbours[b].add(a)
    while neighbours:
        start = next(iter(neighbours))
        ring = [start]
        while True:
            here = ring[-1]
            nxt = neighbours[here].pop()
            neighbours[nxt].remove(here)
            for v in (here, nxt):
                if not neighbours[v]:
                    del neighbours[v]
            if nxt == start:
                break
            ring.append(nxt)
        yield points[ring]


def tower_section(meshes):
    # A diagonal vertical plane contains the kingpin and two opposed M5 posts.
    # Offset 0.013 mm from exact symmetry to avoid coplanar triangle edges.
    normal = np.array([1.,-1.,0.]) / np.sqrt(2)
    horizontal = np.array([1.,1.,0.]) / np.sqrt(2)
    fig, ax = plt.subplots(figsize=(9, 5.8))
    fig.subplots_adjust(left=.025, right=.985, bottom=.045, top=.89)
    for name, (mesh, col) in meshes.items():
        if mesh.bounds[1,2] < 225 or name.startswith(("C2","M8_")):
            continue
        segments = trimesh.intersections.mesh_plane(mesh, normal, normal * .013)
        if not len(segments):
            continue
        for ring in section_loops(segments):
            if len(ring) >= 3:
                ax.add_patch(Polygon(np.column_stack((ring @ horizontal, ring[:,2])),
                                     fc=col, ec="#405665", lw=.55))
    ax.set(xlim=(-152,152), ylim=(230,406), aspect="equal")
    ax.axis("off")
    def note(anchor, label, left, height, col=INK):
        x = -79 if left else 79
        ax.plot([anchor[0], x+7 if left else x-7, x], [anchor[1],height,height],
                lw=.85, color=col)
        ax.plot(*anchor, "o", ms=3, color=col)
        ax.text(x+(-2 if left else 2), height, label, ha="right" if left else "left",
                va="center", fontsize=10, color=col, linespacing=1.3)
    note((6,373), "STS3215 转向舵机", True,382)
    note((7,328), "方头与转向套\n传递转向扭矩", True,339)
    note((-17,304), "两只 6004\n限制主销侧向摆动", True,308)
    note((-14,265), "51104 推力轴承\n承受竖向压力", True,283, "#006a5e")
    note((-16,256), "主销法兰压在叉冠上", True,244)
    note((45.25,360), "塔架 M5 丝杆\n剖面穿过四根中的两根", False,371)
    note((45.25,288.5), "轴承座上方锁紧螺母", False,310)
    note((22,273), "07a 推力座", False,289)
    note((45.25,262), "甲板底部沉孔内的螺母", False,251)
    ax.set_title("转向塔剖面｜穿过主销和两根塔架丝杆", loc="left", color=INK, fontsize=15)
    fig.text(.5,.02,"剖面保留 STEP 内的零件外形。轴承在模型中用环形包络表示。",
             ha="center", fontsize=9, color="#536875")
    fig.savefig(ROOT / "steering_load_section.png", dpi=165, facecolor="white")
    plt.close(fig)


if __name__ == "__main__":
    for family in ("Heiti SC", "PingFang SC", "Noto Sans CJK SC", "Arial Unicode MS"):
        if family in font_manager.get_font_names():
            plt.rcParams["font.family"] = family
            break
    model = read_meshes()
    overview(model)
    tower_section(model)
