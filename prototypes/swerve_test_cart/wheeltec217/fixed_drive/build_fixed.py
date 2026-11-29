"""Fixed-wheel trial using the lower drive assembly and rear chassis of the 217 mm cart."""
from itertools import product, combinations
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(ROOT))
from build_module import jig
from render_views import step_shapes, read_meshes, overview, plt, font_manager
from OCP.BRepPrimAPI import BRepPrimAPI_MakeCone
from OCP.gp import gp_Ax2, gp_Dir, gp_Pnt
from OCP.BRepExtrema import BRepExtrema_DistShapeShape

FORK = tuple(product((-17, 17), (-13, 13)))
DECK = tuple(product((-32, 32), repeat=2))


def cone(x, y, bottom, lower, upper, height):
    axis = gp_Ax2(gp_Pnt(x,y,bottom), gp_Dir(0,0,1))
    return BRepPrimAPI_MakeCone(axis, lower, upper, height).Shape()


def new_deck(original):
    # Fill the five yaw-interface holes in the original board, keeping rear and strap holes.
    blank = jig.fuse(original, jig.box(-43,43,-43,43,258,270))
    blank = jig.translate(blank, dz=-5)
    for x,y in FORK:
        blank = jig.cut(blank, jig.cyl(x,y,252,2.25,14))
    return blank


def retrofit_plate():
    plate = jig.box(-45,45,-45,45,253,258)
    for x,y in FORK:
        plate = jig.cut(plate, jig.cyl(x,y,252,2.25,7))
    for x,y in DECK:
        plate = jig.cut(plate, jig.cyl(x,y,252,2.75,7), cone(x,y,253,5.5,2.75,2.75))
    return plate


def fasteners(parts, top, bolt_length, washer_radius):
    # M4 head and small washer below the fork, washer and nyloc nut above the joint.
    for x,y in FORK:
        parts[f'F_M4_{x}_{y}'] = jig.fuse(jig.cyl(x,y,234,3.5,4),
            jig.cyl(x,y,238,4.5,1), jig.cyl(x,y,238,2,bolt_length),
            jig.cyl(x,y,top,washer_radius,1), jig.cyl(x,y,top+1,4.1,5))


def check(parts):
    count = jig.test({n:(s,jig.bounds(s)) for n,s in parts.items()}, combinations(parts,2))
    # Full rolling extents of tread and hub, checked against the new mounting hardware.
    sweep = jig.fuse(jig.yc(0,-24,108.5,108.5,48), jig.yc(0,24,108.5,15.1,4.4))
    clearance = min(BRepExtrema_DistShapeShape(sweep, s).Value()
                    for n,s in parts.items() if n.startswith('F_'))
    assert clearance >= 17 - 1e-5, clearance
    print(f'{len(parts)} components, {count} candidate intersections checked, '
          f'minimum rolling-envelope clearance to added mount hardware {clearance:.1f} mm.')


def deck_template():
    from xml.etree import ElementTree as ET
    ns = 'http://www.w3.org/2000/svg'
    ET.register_namespace('', ns)
    tree = ET.parse(ROOT/'deck_1to1.svg')
    drawing = tree.getroot()
    for element in list(drawing):
        circle = element.find(f'{{{ns}}}circle')
        if ((circle is not None and circle.get('r') in {'32','2.75'})
                or element.text in {'D64','D5.5'}):
            drawing.remove(element)
    for x,y in FORK:
        ET.SubElement(drawing, f'{{{ns}}}circle', cx=str(x), cy=str(-y), r='2.25',
                      fill='none', stroke='black', **{'stroke-width':'.25'})
    caption = ET.SubElement(drawing, f'{{{ns}}}text', x='-43', y='-25', **{'font-size':'3'})
    caption.text = '4 x D4.5   /   34 x 26'
    tree.write(HERE/'deck_1to1.svg',encoding='utf-8')


def main():
    original = step_shapes(ROOT/'test_cart.step')
    core = {name:s for name,s in original.items()
            if name.startswith(('W','A01','B','C','P0','rear_','M8_post'))}
    direct = dict(core, deck=new_deck(original['deck']))
    fasteners(direct, top=265, bolt_length=35, washer_radius=8)
    check(direct)
    path = HERE/'test_cart.step'
    jig.write_step(direct, path, 'Fixed front drive wheel, 345 x 250 direct-mount cart')
    assert step_shapes(path).keys() == direct.keys()
    deck_template()

    backup = dict(core, deck=original['deck'], F_retrofit_plate=retrofit_plate())
    fasteners(backup, top=258, bolt_length=30, washer_radius=4.5)
    for x,y in DECK:
        backup[f'F_M5_{x}_{y}'] = jig.fuse(cone(x,y,253.5,5,2.5,2.5),
                jig.cyl(x,y,256,2.5,22.5), jig.cyl(x,y,270,8,1), jig.cyl(x,y,271,5,5))
    check(backup)
    plate = jig.translate(backup['F_retrofit_plate'], dx=45, dy=45, dz=-253)
    jig.write_step({'Plate_90x90x5':plate},HERE/'retrofit_plate.step','Plate for previously drilled deck')
    assert len(step_shapes(HERE/'retrofit_plate.step')) == 1
    for family in ('Heiti SC','PingFang SC','Noto Sans CJK SC','Arial Unicode MS'):
        if family in font_manager.get_font_names():
            plt.rcParams['font.family'] = family
            break
    overview(read_meshes(path), HERE/'test_cart.png', fixed=True)


if __name__ == '__main__':
    main()
