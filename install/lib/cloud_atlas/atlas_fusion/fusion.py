"""Atlas Stream. Visual map only. No control, navigation or TF outputs."""
import numpy as np
from collections import deque
from scipy.spatial import cKDTree
from pathlib import Path
from .v7.static_layer import StaticLayer,bins
from .v7.terrain import Terrain,FrameGround,sensor_height
from .poses import world_poses
import time,os,math,json
from denoise import read_pcd,write_new

class RollingTerrain:
    def __init__(self):
        self.model=None;self.filter=None
        self.seeds=deque(maxlen=14);self.last=-np.inf
    def update(self,t,s,p):
        if t-self.last<.55 and self.model is not None:return
        v=p-s
        if self.filter is None:self.filter=FrameGround(sensor_height(v))
        g=self.filter.extract(v)
        r=np.linalg.norm(v[g,:2],axis=1)
        good=g[(r<5.5)&(np.abs(v[g,2]+self.filter.height)<.06+.025*r)]
        if len(good)<25:return
        self.seeds.append(p[good][::4])
        try:self.model=Terrain(np.vstack(self.seeds),reach=4.5)
        except ValueError:return
        self.last=t
    def query(self,p):
        return self.model.query(p) if self.model is not None else np.full(len(p),np.nan)

def anchors(root):
    root=Path(root)
    times=np.loadtxt(root/'times.txt',ndmin=1)
    def mats(k):
        m=np.repeat(np.eye(4)[None],len(times),axis=0)
        m[:,:3]=np.loadtxt(root/(k+'_poses.txt')).reshape(-1,3,4)
        if not np.isfinite(m).all():raise ValueError('invalid poses')
        return m
    if not len(times) or not np.all(np.diff(times)>0):raise ValueError('invalid graph times')
    return list(zip(times,mats('odom'),mats('optimized')))

def rebase(corr,stamps,t,p):
    # Every cell is assigned to the observation that produced its coordinates.
    i=np.searchsorted(stamps,t).clip(0,len(stamps)-1)
    return np.float32(np.einsum('nij,nj->ni',corr[i,:3,:3],p)+corr[i,:3,3])

class WitnessLayer(StaticLayer):
    """Only accept a veto near repeated observed free space, never from missing data."""
    def __init__(self,floor):
        super().__init__(floor,review=True,max_gap=1.)
        self.conflicts={}
    def clear_mask(self,old,sensor,rays,t,*,count=True):
        removed=super().clear_mask(old,sensor,rays,t,count=count)
        if count and removed.any():
            # Store the measured cell, not a synthetic point on the ray.
            for r in old[removed]:
                self.conflicts[int(r['key'])]=(*r['xyz'],r['first'],bool(r['transient']))
        return removed

class Builder:
    def __init__(self,extrinsic):
        self.floor=RollingTerrain()
        self.layer=WitnessLayer(self.floor)
        self.extrinsic=np.asarray(extrinsic)
        self.ts=[];self.origins=[]
        self.witnesses=deque(maxlen=512)
        self.last_view=-np.inf
        self.cost=[];self.gaps=0
        self.probes={};self.failed=0
    def add(self,t,T,points):
        a=time.monotonic()
        s=T[:3,:3]@self.extrinsic+T[:3,3]
        p=points[np.isfinite(points).all(axis=1)]
        if len(p)<150 or (self.ts and t<=self.ts[-1]):return
        self.floor.update(t,s,p)
        if self.floor.model is None or t-self.floor.last>2.:
            self.failed+=1;return
        if self.ts and t-self.ts[-1]>.95:self.gaps+=1
        if not self.layer.observe(t,s,p):return
        self.ts.append(t);self.origins.append(s)
        if self.layer.foreground.history and t-self.last_view>=.39:
            when,eye,depth=self.layer.foreground.history[-1]
            if when==t:
                # A 16-bit conservative range image, 0 for unknown. No full-resolution scan retained.
                self.witnesses.append((len(self.ts)-1,np.floor(np.clip(depth*1000,0,60000)).astype('u2')))
                self.last_view=t
        # Keep measured floor returns in 5 cm columns, with at most one vote per scan.
        r2=np.sum((p[:,:2]-s[:2])**2,axis=1)
        h=s[2]-self.floor.filter.height
        v=p[(r2<8.**2)&(np.abs(p[:,2]-h)<.24)]
        delta=np.abs(v[:,2]-self.floor.query(v))
        v=v[delta<.028]
        ij=np.floor(v[:,:2]*20).astype(np.int64)
        keys=(ij[:,0]<<32)|(ij[:,1]&0xffffffff)
        _,idx=np.unique(keys,return_index=True)
        for k,x in zip(keys[idx].tolist(),v[idx]):
            a0=self.probes.get(k)
            if a0 is None or abs(a0[2]-x[2])>.034:
                self.probes[k]=(x[0],x[1],x[2],t,1)
            else:
                n=min(a0[4]+1,25)
                self.probes[k]=(a0[0]+(x[0]-a0[0])/n,a0[1]+(x[1]-a0[1])/n,a0[2]+(x[2]-a0[2])/n,t,n)
        self.cost.append(time.monotonic()-a)
    def finish(self,root,src,dest):
        root=Path(root)
        if len(self.ts)<5 or self.ts[-1]-self.ts[0]<3.2:raise ValueError('not enough independent evidence')
        times=np.array(self.ts)
        graph=anchors(root)
        corrected=world_poses([(t,np.eye(4),None) for t in times],graph)
        translation=np.max(np.linalg.norm(corrected[:,:3,3],axis=1))
        rotation=np.max(np.linalg.norm(corrected[:,:3,:3]-np.eye(3),axis=(1,2)))
        # Large closures require a rebuild from the original session, not a speculative edit.
        if translation>.5 or rotation>.13:raise ValueError('large pose correction; keep original')
        # Recheck the complete track against all supported samples before DUFOMap finalization.
        support=np.asarray([x for x in self.probes.values() if x[4]>=2])
        if len(support)<50:raise ValueError('floor support incomplete')
        self.floor.model=Terrain(support[:,:3],reach=1.6)
        for key,v in list(self.layer.tiles.items()):
            z=self.floor.query(v['xyz'])
            height=v['xyz'][:,2]-z
            self.layer.tiles[key]=v[np.isfinite(height)&(height>=0)&(height<=2.50)]
        _,metric=self.layer.finish()
        cells=self.layer.final
        stable=cells[~cells['floor']]
        xyz=rebase(corrected,times,stable['first'],stable['xyz'])
        if len(xyz)<100:raise ValueError('insufficient confirmed structure')
        ground=rebase(corrected,times,support[:,3],support[:,:3])
        terrain=Terrain(ground,reach=1.6)
        origin=rebase(corrected,times,times,np.array(self.origins))
        head,cloud=read_pcd(src)
        q=cloud[:,:3]
        z=q[:,2]-terrain.query(q)
        in_view=(cKDTree(origin[:,:2]).query(q[:,:2],distance_upper_bound=12.)[0]<12.)
        mask=in_view&(z>.065)&(z<2.45)
        # Never use the absence of a ray in unknown terrain as evidence.
        # Keep measured surfaces backed by nearby stable columns at the proper height.
        near=cKDTree(xyz*[1,1,.60]).query(q[mask]*[1,1,.60],distance_upper_bound=.145)[0]
        keep=np.ones(len(q),bool)
        keep[mask]=np.isfinite(near)
        # Require positive evidence that the ray previously traversed this position
        # before a missing confirmation can remove it from the visual layer.
        conflict=np.asarray(list(self.layer.conflicts.values()))
        foot_removed=0
        if len(conflict)>=3:
            veto=rebase(corrected,times,conflict[:,3],conflict[:,:3])
            candidates=np.flatnonzero(~keep)
            # A local group of cleared voxels can support the same thin foreground column.
            scale=np.array([1.,1.,.42])
            dist=cKDTree(veto*scale).query(q[candidates]*scale,k=2,distance_upper_bound=.21)[0]
            keep[candidates]=~np.isfinite(dist[:,1])
            # Near-floor partial silhouettes are common under occlusion. Require a cleared
            # upper column in TWO height bands and independent measured floor underneath.
            # A confirmed low structure, ledge or rail is never in candidates.
            low=candidates[keep[candidates]&(z[candidates]>.075)&(z[candidates]<.23)]
            if len(low):
                vh=veto[:,2]-terrain.query(veto)
                pts=q[low,:2]
                valid=cKDTree(ground[:,:2]).query(pts,k=3)[0][:,-1]<.145
                for lo,hi in [(.23,.75),(.75,1.85)]:
                    obs=veto[(vh>lo)&(vh<hi)]
                    if len(obs)<2:valid[:]=False;break
                    valid&=cKDTree(obs[:,:2]).query(pts,k=2)[0][:,-1]<.165
                keep[low[valid]]=False
                foot_removed=int(valid.sum())
        else:keep[:]=True
        # Review weak, low returns against later free-space observations as well.
        # Retained depth is a min over the local beam neighbourhood. Unknown/occluded
        # areas and all confirmed structures remain untouched.
        residual=np.flatnonzero(mask&keep&(z>.075)&(z<.25))
        if len(residual):
            loc=q[residual]
            unsure=~np.isfinite(cKDTree(xyz*[1,1,.60]).query(loc*[1,1,.60],distance_upper_bound=.21)[0])
            backed=cKDTree(ground[:,:2]).query(loc[:,:2],k=3)[0][:,-1]<.115
            ids=residual[unsure&backed]
            if len(ids):
                v=q[ids]
                votes=np.zeros(len(v),np.int32)
                first=np.full(len(v),np.inf);last=np.full(len(v),-np.inf)
                for it,depth in self.witnesses:
                    a,b,r=bins((v-origin[it])@corrected[it,:3,:3])
                    positive=(r>.35)&(r<8.)&(depth[b,a]*.001>r+np.maximum(.24,.035*r))
                    votes+=positive
                    first[positive]=np.minimum(first[positive],times[it])
                    last[positive]=times[it]
                cleared=(votes>=3)&(last-first>.72)
                foot_removed+=int(cleared.sum())
                keep[ids[cleared]]=False
        if self.gaps or self.failed>2:
            keep[:]=True
        if keep.sum()<.75*len(q):raise ValueError('unexpectedly high rejection')
        same=cloud[keep]
        floor=q[np.abs(z)<.045]
        if not len(floor):raise ValueError('no RPGO floor support')
        delta=cKDTree(floor[:,:2]).query(ground[:,:2])[0]
        terrain_err=np.abs(ground[:,2]-terrain.query(ground))
        # Add measured samples only, attached to existing measured ground.
        use=(delta>.038)&(delta<.35)&(terrain_err<.025)
        extra=np.zeros((int(use.sum()),4),np.float32)
        extra[:,:3]=ground[use]
        output=np.vstack([same,extra])
        write_new(Path(dest),head,output)
        return dict(foot_removed=foot_removed,scans=len(times),max_time_gap=float(np.max(np.diff(times))),missing_floor=self.failed,
            layer_sec=sum(self.cost),frame_ms=np.round(np.percentile(self.cost,[50,95,100])*1000,3).tolist(),
            active=len(xyz),probes=len(support),max_adjust=translation,kept=len(same),removed=int((~keep).sum()),
            ground_added=len(extra),cells_cleared=int(metric['cleared']),filtered=len(output))



