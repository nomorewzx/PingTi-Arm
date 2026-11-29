"""Assembly views and dimensioned board drilling coordinates."""
import matplotlib
matplotlib.use('Agg')
import numpy as np
import matplotlib.pyplot as plt
from matplotlib.collections import PolyCollection
from matplotlib.colors import to_rgb
from matplotlib.patches import Rectangle, Circle
from matplotlib.tri import Triangulation

def project(ax,meshes,eye,delta=None):
    """Orthographic rasterizer, depth-tested for large panels in front of small parts."""
    eye=np.array(eye,dtype=float)
    eye/=np.linalg.norm(eye)
    right=np.cross([0,0,1],eye);right/=np.linalg.norm(right)
    up=np.cross(eye,right)
    light=np.array([-.45,.3,.84])
    triangles=[]; colors=[]
    for name,(mesh,color) in meshes.items():
        tris=mesh.triangles.copy()
        if delta:tris+=np.array(delta.get(name,(0.,0.,0.)))
        keep=mesh.face_normals@eye>.0001
        tris=tris[keep]
        triangles.extend(np.stack((tris@right,-(tris@up),tris@eye),axis=-1))
        colors.extend(np.clip((.67+.32*np.maximum(0,mesh.face_normals[keep]@light))[:,None]*np.array(to_rgb(color)),0,1))
    tris=np.asarray(triangles)
    xy=tris[:,:,:2];xy-=xy.min(axis=(0,1))
    xy*=900/xy.max()
    w,h=np.ceil(xy.max(axis=(0,1))).astype(int)+3
    img=np.full((h,w,3),255,dtype=np.uint8); depth=np.full((h,w),-np.inf)
    for tri,col in zip(tris,colors):
        x,y,z=tri.T
        x0,x1=max(0,int(x.min())),int(np.ceil(x.max()))+1
        y0,y1=max(0,int(y.min())),int(np.ceil(y.max()))+1
        gx=np.arange(x0,x1)[None,:]+.5;gy=np.arange(y0,y1)[:,None]+.5
        den=(y[1]-y[2])*(x[0]-x[2])+(x[2]-x[1])*(y[0]-y[2])
        if abs(den)<1e-7: continue
        a=((y[1]-y[2])*(gx-x[2])+(x[2]-x[1])*(gy-y[2]))/den
        b=((y[2]-y[0])*(gx-x[2])+(x[0]-x[2])*(gy-y[2]))/den
        c=1-a-b
        zz=a*z[0]+b*z[1]+c*z[2]
        sub=depth[y0:y1,x0:x1]
        mask=(a>=-1e-7)&(b>=-1e-7)&(c>=-1e-7)&(zz>sub)
        sub[mask]=zz[mask];img[y0:y1,x0:x1][mask]=(255*col).astype(np.uint8)
    ax.imshow(img);ax.axis('off')
def render_sheet(meshes,path):
    fig,axes=plt.subplots(1,2,figsize=(13,6.2),layout='constrained')
    project(axes[0],meshes,[-1,1.8,1.1])
    skip=('rear_','deck_','M8_','M5_')
    module={n:m for n,m in meshes.items() if not n.startswith(skip)}
    delta={}
    for n in module:
        if n.startswith('05_'):delta[n]=(0,115,0)
        elif n.startswith('3250_'):delta[n]=(0,67,0)
        elif n.startswith('03_'):delta[n]=(0,40,0)
        elif n.startswith(('09_','3215_')):delta[n]=(0,0,75)
        elif n.startswith(('07_','07a_','6004_','51104_','20mm_','08_','08a_')):delta[n]=(0,0,35)
    project(axes[1],module,[-1,2,.8],delta)
    for ax,title in zip(axes,['Compact three-wheel test rig','Front module / partial exploded view']):
        ax.set_title(title,fontsize=15,color='#26495a')
    fig.savefig(path,dpi=140,facecolor='white');plt.close(fig)
def drill_templates(folder, rear_shift=0):
    # A single SVG per board, physical units for full-scale plotting. SVG y is reversed.
    for name,x0,x1,front in [('deck',-52,273+rear_shift,True),
                             ('crossbar',164+rear_shift,254+rear_shift,False)]:
        w=x1-x0
        lines=[f'<svg xmlns="http://www.w3.org/2000/svg" width="{w}mm" height="250mm" viewBox="{x0} -125 {w} 250">',f'<rect x="{x0+.25}" y="-124.75" width="{w-.5}" height="249.5" fill="white" stroke="black" stroke-width=".5"/>']
        def hole(x,y,r,label):
            lines.append(f'<g fill="none" stroke="#16475b" stroke-width=".25"><circle cx="{x}" cy="{-y}" r="{r}"/><path d="M{x-3},{-y}h6 M{x},{-y-3}v6"/></g><text x="{x+1}" y="{-y-4}" font-size="2.6">{label}</text>')
        if front:
            hole(0,0,32,'D64')
            for x in [-32,32]:
                for y in [-32,32]:hole(x,y,2.75,'D5.5')
            for x in [64,117]:
                for y in [-36,36]:
                    lines.append(f'<rect x="{x-11}" y="{-y-2.5}" width="22" height="5" fill="none" stroke="black" stroke-width=".3"/>')
        else:
            for y in [-88,88]:hole(209+rear_shift,y,1,'caster centre / transfer plate holes')
        for x in [174+rear_shift,244+rear_shift]:
            for y in [-47,47]:hole(x,y,4.5,'D9')
        lines.extend([f'<path d="M{x0+10},108v3 h50 v-3" fill="none" stroke="black" stroke-width=".45"/>',f'<text x="{x0+10}" y="117" font-size="3.5">50 mm / TOP / actual size</text></svg>'])
        (folder/(name+'_1to1.svg')).write_text('\n'.join(lines))
