"""Export the Ø85 bench-only PETG parts. Run with the desired STL output directory."""
import argparse
from math import pi
from pathlib import Path
import sys

import numpy as np
from OCP.BRepAlgoAPI import BRepAlgoAPI_Common
from OCP.BRepCheck import BRepCheck_Analyzer
from OCP.BRepGProp import BRepGProp
from OCP.GProp import GProp_GProps
from OCP.IFSelect import IFSelect_RetDone
from OCP.ShapeUpgrade import ShapeUpgrade_UnifySameDomain
from OCP.STEPControl import STEPControl_Reader

BASELINE = Path(__file__).resolve().parents[1] / "wheel152"
sys.path.insert(0, str(BASELINE))
import build_module as baseline
from build import cut, cyl, fuse, mesh_for, px

def volume(part):
    properties = GProp_GProps()
    BRepGProp.VolumeProperties_s(part, properties)
    return properties.Mass()

def read_metal(name):
    reader = STEPControl_Reader()
    assert reader.ReadFile(str(BASELINE / "metal" / name)) == IFSelect_RetDone
    assert reader.TransferRoots()
    return reader.OneShape()

def tap_drills(plate, holes, thread_radius, drill_radius, thickness):
    original_volume = volume(plate)
    for x, y in holes:
        plate = fuse(plate, cyl(x, y, 0, thread_radius + 0.04, thickness))
        plate = cut(plate, cyl(x, y, -1, drill_radius, thickness + 2))
    added = len(holes) * pi * (thread_radius**2 - drill_radius**2) * thickness
    assert abs(volume(plate) - original_volume - added) < 0.001
    return plate

def trim_bearing_shoulder(part, z, height):
    outer = cyl(0, 0, z, 18.35, height + 0.05)
    inner = cyl(0, 0, z - 0.1, 17.9, height + 0.2)
    trimmed = cut(part, cut(outer, inner))
    removed = pi * (18.3**2 - 17.9**2) * height
    assert abs(volume(part) - volume(trimmed) - removed) < 0.001
    return trimmed

def split_hub():
    metal = read_metal("M03_drive_8mm_split_hub.step")
    # Close the original M3 thread envelope only on the tapped side of the slit.
    half_hole = px(-18, -11.7, 8, 1.54, 17.5)
    stock = cyl(0, 0, 0, 17, 17.5)
    fill = BRepAlgoAPI_Common(half_hole, stock).Shape()
    hub = cut(fuse(metal, fill), px(-19, -11.7, 8, 1.25, 18.5))
    restored = cut(hub, px(-18, -11.7, 8, 1.5, 17.5))
    assert volume(cut(restored, metal)) + volume(cut(metal, restored)) < 0.001
    hub = baseline.jig.rotate(hub, (0, 0, 0), (1, 0, 0), 180)
    return baseline.jig.translate(hub, dz=17.5)

def export(part, destination, dimensions):
    cleaner = ShapeUpgrade_UnifySameDomain(part, True, True, False)
    cleaner.Build()
    solid = cleaner.Shape()
    assert BRepCheck_Analyzer(solid).IsValid()
    mesh = mesh_for(destination.stem, solid, destination)
    np.testing.assert_allclose(mesh.extents, dimensions, atol=0.025)
    assert abs(mesh.bounds[0, 2]) < 0.0001 and mesh.is_winding_consistent

def build(output):
    output.mkdir(parents=True, exist_ok=True)
    fork_plate = read_metal("M01_fork_inner_ring_plate.step")
    fork_plate = tap_drills(fork_plate, baseline.FORK, 2, 1.65, 5)
    export(trim_bearing_shoulder(fork_plate, 5, 2), output / "M01_PETG_inner_plate.stl", (64, 50, 7))
    chassis_plate = read_metal("M02_chassis_outer_ring_plate.step")
    chassis_plate = tap_drills(chassis_plate, baseline.OUTER, 1.5, 1.25, 8)
    export(chassis_plate, output / "M02_PETG_chassis_plate.stl", (112, 112, 8))
    export(split_hub(), output / "M03_PETG_split_hub.stl", (34, 34, 17.5))
    baseline.jig.D = baseline.D
    baseline.steering()
    dog = baseline.jig.translate(baseline.jig.PARTS["P03_steer_dog"][0], dz=-203)
    export(trim_bearing_shoulder(dog, 0, 4), output / "P03_PETG_matching_steer_dog.stl", (35.8, 35.8, 17))

if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    build(parser.parse_args().output)
