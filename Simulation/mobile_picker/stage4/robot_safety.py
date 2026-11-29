"""Robot-only geometric guard. No orchard model, camera pixels or world poses."""
import json
from pathlib import Path
import mujoco,numpy as np,coal
HERE=Path(__file__).resolve().parent

class RobotSafety:
    def __init__(self, model_dir=HERE):
        self.manifest=json.loads((model_dir/'collision_manifest.json').read_text());self.margin=self.manifest['safety_clearance_m']
        self.m=mujoco.MjModel.from_xml_path(str(model_dir/'robot_guard.xml'));self.d=mujoco.MjData(self.m)
        self.adr={self.m.joint(i).name:int(self.m.jnt_qposadr[i]) for i in range(self.m.njnt)}
        self.parts=self.manifest['parts'];self.ids=np.array([self.m.geom(p['geom']).id for p in self.parts])
        pairs=[]
        for i,a in enumerate(self.parts):
            for j in range(i+1,len(self.parts)):
                b=self.parts[j]
                if a['body']==b['body']:continue
                if (a['contype']&b['conaffinity']) or (b['contype']&a['conaffinity']):pairs.append((i,j))
        self.pairs=np.array(pairs,dtype=int);self.local_centers=[];self.local_halves=[]
        for id in self.ids:
            mesh=self.m.geom_dataid[id];a=self.m.mesh_vertadr[mesh];v=self.m.mesh_vert[a:a+self.m.mesh_vertnum[mesh]]
            self.local_centers.append((v.min(axis=0)+v.max(axis=0))/2);self.local_halves.append(np.ptp(v,axis=0)/2)
        self.local_centers=np.array(self.local_centers);self.local_halves=np.array(self.local_halves)
        loader=coal.MeshLoader();self.convex=[]
        for part in self.parts:
            mesh=loader.load(part['file']);mesh.buildConvexHull(True,'Qt');self.convex.append(mesh.convex)
        self.request=coal.DistanceRequest();self.request.enable_signed_distance=True;self.request.gjk_tolerance=1e-9
        self._coal_tfs={};self.calls=0;self.queries=0
    def _distance(self,i,j):
        transforms=[]
        for index in [i,j]:
            part=self.parts[index];body=part['body']
            if body not in self._coal_tfs:
                bid=self.m.body(body).id;R=self.d.xmat[bid].reshape(3,3)
                self._coal_tfs[body]=coal.Transform3s(R,self.d.xpos[bid]+R@np.array(part['offset']))
            transforms.append(self._coal_tfs[body])
        result=coal.DistanceResult();self.queries+=1
        return float(coal.distance(self.convex[i],transforms[0],self.convex[j],transforms[1],self.request,result))
    def state(self,q,cap=.15):
        for n,v in q.items():
            if n in self.adr:self.d.qpos[self.adr[n]]=v
        mujoco.mj_forward(self.m,self.d);self._coal_tfs={}
        R=self.d.geom_xmat[self.ids].reshape(-1,3,3);centers=self.d.geom_xpos[self.ids]+np.einsum('nij,nj->ni',R,self.local_centers);half=np.einsum('nij,nj->ni',np.abs(R),self.local_halves)
        a,b=self.pairs.T;gap=np.maximum(np.abs(centers[a]-centers[b])-half[a]-half[b],0);bound=np.linalg.norm(gap,axis=1)
        best=float(cap);which=None
        for index in np.argsort(bound):
            if bound[index]>best:break
            i,j=self.pairs[index];distance=self._distance(int(i),int(j))
            if distance<best:best=distance;which=(int(i),int(j))
        self.calls+=1
        return {'minimum_clearance_m':best,'pair':None if which is None else [self.parts[i]['name'] for i in which],'pair_geoms':None if which is None else [self.parts[i]['geom'] for i in which],'clearance_satisfied':best>=self.margin}
    def segment(self,start,goal,margin=None,max_depth=14):
        """Certify separation over joint-linear intervals with adaptive bounds.

        Shared-ancestor joint motion cancels in pair-relative geometry. For
        remaining angular joints, 2.5 m per radian bounds relative point motion;
        translation joints contribute their absolute displacement directly.
        """
        margin=self.margin if margin is None else margin
        names=sorted(set(start)|set(goal));checked=0;minimum=.15
        if not hasattr(self,'chains'):
            self.chains=[]
            for p in self.parts:
                body=self.m.body(p['body']).id;chain=set()
                while body:
                    for j in range(int(self.m.body_jntadr[body]),int(self.m.body_jntadr[body]+self.m.body_jntnum[body])):
                        if j>=0:chain.add(self.m.joint(j).name)
                    body=int(self.m.body_parentid[body])
                self.chains.append(chain)
        if not hasattr(self,'weight_cache'):self.weight_cache={}
        key=tuple(names)
        if key not in self.weight_cache:
            varying=[self.chains[i]^self.chains[j] for i,j in self.pairs]
            self.weight_cache[key]=np.array([[0. if n not in chain else (1. if n.startswith('lift_') else 2.5) for n in names] for chain in varying])
        weights=self.weight_cache[key]
        def check(a,b,subset,depth):
            nonlocal checked,minimum
            mid={n:(a[n]+b[n])/2 for n in names}
            for n,v in mid.items():
                if n in self.adr:self.d.qpos[self.adr[n]]=v
            mujoco.mj_forward(self.m,self.d);self._coal_tfs={};checked+=1
            R=self.d.geom_xmat[self.ids].reshape(-1,3,3)
            centers=self.d.geom_xpos[self.ids]+np.einsum('nij,nj->ni',R,self.local_centers)
            half=np.einsum('nij,nj->ni',np.abs(R),self.local_halves)
            aa,bb=self.pairs[subset].T
            bound=np.linalg.norm(np.maximum(abs(centers[aa]-centers[bb])-half[aa]-half[bb],0),axis=1)
            sweep=weights[subset]@np.array([abs(b[n]-a[n]) for n in names])/2
            unresolved=[]
            for local in np.flatnonzero(bound<=margin+sweep):
                index=int(subset[local]);i,j=self.pairs[index];threshold=float(margin+sweep[local])+1e-10
                distance=self._distance(int(i),int(j))
                minimum=min(minimum,distance)
                if distance<margin-1e-10:
                    return False,{'minimum_clearance_m':distance,'pair':[self.parts[i]['name'],self.parts[j]['name']]}
                if distance<threshold-1e-9:unresolved.append(index)
            if not unresolved:return True,None
            if depth>=max_depth:return False,{'reason':'continuous_bound_unresolved'}
            subset=np.array(unresolved,dtype=int);ok,r=check(a,mid,subset,depth+1)
            return check(mid,b,subset,depth+1) if ok else (ok,r)
        for q in [start,goal]:
            r=self.state(q);checked+=1;minimum=min(minimum,r['minimum_clearance_m'])
            if r['minimum_clearance_m']<margin:return {'safe':False,'checked_states':checked,'minimum_clearance_m':minimum,'violation':r}
        ok,r=check(start,goal,np.arange(len(self.pairs)),0)
        return {'safe':ok,'checked_states':checked,'certified_clearance_m':margin if ok else None,'sampled_distance_lower_bound_m':minimum,'violation':r,'bound':'Pair-relative joint chains, 2.5 m per radian, adaptive midpoint intervals'}
