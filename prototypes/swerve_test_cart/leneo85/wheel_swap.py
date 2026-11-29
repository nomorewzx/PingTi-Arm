"""Fit LeNeo's left drive wheel into the released 152 mm module, without changing its supports.

Pass hardware/leneo.step and left_drive_wheel_link__rubber.obj from LeNeo as arguments.
"""
import argparse
from itertools import combinations
from pathlib import Path
from tempfile import TemporaryDirectory
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib import font_manager
import numpy as np
import trimesh
from OCP.BRepExtrema import BRepExtrema_DistShapeShape
from OCP.Quantity import Quantity_Color, Quantity_TOC_RGB
from OCP.XCAFDoc import XCAFDoc_ColorGen

DEST = Path(__file__).resolve().parent
sys.path[:0] = [str(DEST.parent / sub) for sub in ("wheeltec217","wheeltec213","cad")]
import design as jig
from render_views import step_shapes
from verify import bounds, test

DROP = (152 - 85)/2
TIRE, RIM, HUB = "W01_LeNeo_85x33_4", "W02_LeNeo_12_spoke", "W03_LeNeo_8mm_hub_ref"
SOURCE_PARTS = ["85×33.4mm橡胶胎纹 L（仅外观参考，不打印）","85mm轮 黑色12辐轮毂 L（接口参考）","Ø8锁紧轮毂 L（示意）"]

def color(name):
    if name.startswith("W01"): return "#333c45"
    if name.startswith("W02"): return "#59626c" if name == RIM else "#b68245"
    if name.startswith("P0"): return "#5187a1"
    if name.startswith(("C06","F02")): return "#b77550"
    if name.startswith(("Y01","Y02")): return "#52968b"
    if name.startswith("F06"): return "#cfb085"
    if name.startswith(("C03","Y03")): return "#b98d4e"
    return "#a6b4bc"

def replace_wheel(original, supplier):
    changed = {n:jig.translate(s,dz=-DROP) for n,s in original.items() if not n.startswith(("W01","W02"))}
    tire, rim, hub = (supplier[n] for n in SOURCE_PARTS)
    bb = np.array(bounds(tire)).reshape(2,3)
    np.testing.assert_allclose(bb[1]-bb[0],[33.4,85,85],atol=.001)
    centre = bb.mean(axis=0)
    def on_axle(shape):
        local = jig.translate(shape,*(-centre))
        return jig.translate(jig.rotate(local,(0,0,0),(0,0,1),90),dz=42.5)
    rim = on_axle(rim)
    outer_band = on_axle(tire)
    # The source STEP only represents the outermost band of rubber. Fill the sidewall
    # between that band and the rim as a nominal envelope; tread comes from the visual mesh.
    rim_radius = (bounds(rim)[3]-bounds(rim)[0])/2
    wall = jig.cut(jig.yc(0,-16.7,42.5,39,33.4),jig.yc(0,-18,42.5,rim_radius,36))
    changed.update({TIRE:jig.fuse(outer_band,wall),RIM:rim,HUB:on_axle(hub)})
    return changed

def write_colored_step(parts, path):
    b = jig.base
    doc = b.TDocStd_Document(b.TCollection_ExtendedString("Swerve85"))
    b.XCAFApp_Application.GetApplication_s().NewDocument(b.TCollection_ExtendedString("MDTV-XCAF"),doc)
    st = b.XCAFDoc_DocumentTool.ShapeTool_s(doc.Main())
    ct = b.XCAFDoc_DocumentTool.ColorTool_s(doc.Main())
    compound = jig.TopoDS_Compound()
    jig.BRep_Builder().MakeCompound(compound)
    root = st.AddShape(compound,True)
    b.TDataStd_Name.Set_s(root,b.TCollection_ExtendedString("LeNeo 85 mm wheel in 152 mm fork"))
    for name,shape in parts.items():
        lab = st.AddShape(shape,False)
        b.TDataStd_Name.Set_s(lab,b.TCollection_ExtendedString(name))
        ct.SetColor(lab,Quantity_Color(*matplotlib.colors.to_rgb(color(name)),Quantity_TOC_RGB),XCAFDoc_ColorGen)
        st.AddComponent(root,lab,jig.TopLoc_Location())
    st.UpdateAssemblies()
    writer = b.STEPCAFControl_Writer()
    writer.SetNameMode(True)
    writer.SetColorMode(True)
    assert writer.Transfer(doc,b.STEPControl_AsIs)
    assert writer.Write(str(path)) == b.IFSelect_RetDone

def check(parts, original):
    bb = {n:np.array(bounds(s)) for n,s in parts.items()}
    old = {n:np.array(bounds(s)) for n,s in original.items()}
    np.testing.assert_allclose(bb[TIRE][[2,5]],[0,85],atol=.001)
    for n in original:
        if not n.startswith("W"):
            np.testing.assert_allclose(bb[n]-old[n],[0,0,-DROP,0,0,-DROP],atol=.001)
    test({n:(s,bb[n]) for n,s in parts.items()},combinations(parts,2))
    low = min((v[2],n) for n,v in bb.items() if n not in (TIRE,RIM,HUB))
    # Bound all rotational positions of the tread and projecting hub.
    envelope = jig.fuse(jig.yc(0,-16.7,42.5,42.5,33.4),jig.yc(0,16.7,42.5,8.01,4.01))
    obstacles = [n for n in parts if n.startswith(("P01","B","C2_","R2_","R3_"))]
    gaps = [BRepExtrema_DistShapeShape(envelope,parts[n]).Value() for n in obstacles]
    assert min(gaps)>0
    print(f"Frame underside {bb['F06_reference_12mm_chassis'][2]:.1f}, top {max(v[5] for v in bb.values()):.1f}, "
          f"lowest non-wheel {low[0]:.1f} ({low[1]}), wheel envelope gap {min(gaps):.2f}, {len(parts)} components")
    assert abs(low[0]-23.5)<.001 and low[1].startswith("P02")

def meshes_from(parts, tmp):
    return {n:(jig.mesh_for(n,s,tmp/(n+".stl")),color(n)) for n,s in parts.items()}

def render_crop(meshes, eye):
    fig, ax = plt.subplots(figsize=(2,2))
    jig.project(ax,meshes,eye)
    img = np.asarray(ax.images[0].get_array()).copy()
    plt.close(fig)
    rows,cols=np.where(np.any(img<248,axis=2))
    return img[rows.min():rows.max()+1,cols.min():cols.max()+1]

def images(parts, before, visual):
    for name in ("PingFang SC","Heiti SC","Noto Sans CJK SC"):
        if name in font_manager.get_font_names():
            plt.rcParams["font.family"]=name
            break
    with TemporaryDirectory() as tmp:
        current = meshes_from(parts,Path(tmp))
        ref = {n:(m.copy(),c) for n,(m,c) in current.items() if n not in (TIRE,RIM,HUB)}
        for m,c in ref.values(): m.apply_translation((0,0,DROP))
        ref.update(meshes_from({n:s for n,s in before.items() if n.startswith("W")},Path(tmp)))
    tread = trimesh.load_mesh(visual,process=False)
    tread.apply_scale(1000)
    np.testing.assert_allclose(tread.extents,[85,33.4,85],atol=.01)
    tread.apply_transform(trimesh.transformations.rotation_matrix(np.pi,[0,0,1]))
    tread.apply_translation((0,0,42.5))
    current[TIRE] = tread,color(TIRE)
    hero = render_crop(current,[-1.05,-1.6,.50])
    side85 = render_crop(current,[0,-1,0])
    side152 = render_crop(ref,[0,-1,0])
    fig=plt.figure(figsize=(13,6),facecolor="white")
    grid=fig.add_gridspec(1,2,width_ratios=[.92,1.38],left=.04,right=.98,top=.87,bottom=.12,wspace=.08)
    ax=fig.add_subplot(grid[0]); ax.imshow(hero); ax.axis('off')
    ax.set_title("Ø85 mm 换轮总成",fontsize=15,color="#244554",pad=10)
    ax=fig.add_subplot(grid[1]); ax.set_aspect("equal"); ax.axis('off')
    ax.set_title("同一地面、同一比例",fontsize=15,color="#244554",pad=10)
    ax.set_xlim(-92,239); ax.set_ylim(-22,290)
    ax.plot([-89,234],[0,0],color="#80919b",lw=1)
    for cx, raster, top, frame, name in ((-16,side152,276,211,"原轮 Ø152"),(156,side85,242.5,177.5,"LeNeo Ø85")):
        width=top*raster.shape[1]/raster.shape[0]
        ax.imshow(raster,extent=(cx-width/2,cx+width/2,0,top),zorder=1)
        ax.text(cx,-9,name,va="top",ha="center",fontsize=12,color="#263d4a")
        ax.plot([cx+56,cx+73],[frame,frame],lw=1,c="#00826d")
        ax.text(cx+74,frame,f"{frame:g}",va="center",fontsize=11,color="#006d5e")
        ax.text(cx,top+6,f"{top:g}",va="bottom",ha="center",fontsize=11,color="#50616a")
    fig.text(.50,.045,"绿色标注为车架底面离地高度（mm）。上方数字为模块总高，浅棕色为原设计的 12 mm 车架样板。",ha="center",fontsize=11,color="#455a65")
    fig.savefig(DEST/"wheel_swap.png",dpi=155,facecolor="white"); plt.close(fig)

if __name__=="__main__":
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument("leneo_step",type=Path)
    ap.add_argument("rubber_obj",type=Path)
    args=ap.parse_args()
    original=step_shapes(DEST.parent/"wheel152"/"module.step")
    parts=replace_wheel(original,step_shapes(args.leneo_step))
    path=DEST/"module.step"
    write_colored_step(parts,path)
    reread=step_shapes(path)
    assert reread.keys()==parts.keys()
    check(reread,original)
    images(reread,original,args.rubber_obj)
