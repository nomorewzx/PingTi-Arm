"""Check the reference assembly and yaw sweep of the modeled rigid solids."""
from itertools import combinations
from OCP.Bnd import Bnd_Box
from OCP.BRepBndLib import BRepBndLib
from OCP.STEPControl import STEPControl_Reader
import build as model

def bounds(s):
    b=Bnd_Box()
    BRepBndLib.AddOptimal_s(s,b,False,False)
    return b.Get()
def interference(a,b):
    c=model.BRepAlgoAPI_Common(a,b).Shape()
    p=model.GProp_GProps()
    model.BRepGProp.VolumeProperties_s(c,p)
    return p.Mass()
def test(items,pairs):
    count=0
    for l,r in pairs:
        a,ab=items[l];b,bb=items[r]
        if any(min(ab[i+3],bb[i+3])-max(ab[i],bb[i])<1e-5 for i in range(3)):continue
        count+=1
        v=interference(a,b)
        assert v<0.02,(l,r,v)
    return count
if __name__=='__main__':
    model.wheel();model.fork();model.steering();model.chassis()
    shapes={n:s for n,(s,*_) in model.PARTS.items()}
    moving={n for n in shapes if n.startswith(('01_','02_','03_','04_','05_','06_','6001_','inner_','left_','head_','M12_','3250_'))}
    # Includes kingpin and fork. The coaxial steering bearings, collar and socket are
    # mating interfaces checked at home; their relative bearing/spline rotation is intentional.
    obstacles={n for n in shapes if n.startswith(('deck_','rear_','M5_','M8_','07_','07a_','09_','3215_body'))}
    items={n:(s,bounds(s)) for n,s in shapes.items()}
    count=test(items,combinations(shapes,2))
    print('Home pose:',len(shapes),'modeled components;',count,'exact intersections after AABB filter.',flush=True)
    for angle in [-90,-75,-60,-45,-30,-15,15,30,45,60,75,90]:
        check=items.copy()
        for n in moving:
            s=model.rotate(shapes[n],(0,0,0),(0,0,1),angle)
            check[n]=s,bounds(s)
        count+=test(check,((m,f) for m in moving for f in obstacles))
    reader=STEPControl_Reader()
    assert reader.ReadFile(str(model.ROOT/'cad'/'assembly.step'))==model.IFSelect_RetDone
    assert reader.TransferRoots()>0
    print('STEP re-imported. 13 yaw samples from -90 to +90 degrees passed; exact checks:',count)
