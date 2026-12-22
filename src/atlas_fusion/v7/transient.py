"""Temporal free-space consistency and compact foreground grouping for dense mapping.
Only defers new map entries. Never modifies the live scan or deletes existing structure.
"""
from collections import deque
import numpy as np
from scipy.ndimage import label, maximum_filter

class Foreground:
    def __init__(self):
        self.history=deque(maxlen=6)
        self.blocked=np.empty(0,np.int64)
        self.frames=0

    def observe(self,t,sensor,groups,rays,bins):
        self.blocked=np.empty(0,np.int64)
        while self.history and t-self.history[0][0]>2.6:self.history.popleft()
        if groups:
            k=np.concatenate([v[0] for v in groups.values()])
            p=np.vstack([v[1] for v in groups.values()])
            h=np.concatenate([v[2] for v in groups.values()])
            good=(h>.055)&(h<2.45)
            if good.any():
                self.blocked=self.candidates(k[good],p[good],h[good],bins)
                self.frames+=int(len(self.blocked)>0)
        # Store conservative coverage and the closest measured range only.
        # No fine-depth images, point clouds or world-scale free-space grid.
        if np.any(rays.valid):
            depth=np.where(rays.valid&rays.support,rays.near,0).astype('f')
            self.history.append((t,sensor.copy(),depth))

    def candidates(self,key,p,h,bins):
        # Work on XY columns of an individual 15 m scan in the map frame.
        # Packed keys group all heights of the same column within each tile.
        col=key>>21
        st=np.r_[0,np.flatnonzero(np.diff(col))+1]
        q=col[st]
        x,y=q>>21,q&0x1fffff
        x=x-x.min()+1;y=y-y.min()+1
        shape=(int(x.max()+2),int(y.max()+2))
        if shape[0]*shape[1]>200000:raise ValueError('foreground window too large')
        zmax=np.maximum.reduceat(h,st)
        grid=np.zeros(shape,bool)
        grid[x,y]=zmax>.21
        components,n=label(grid,np.ones((3,3),bool))
        if not n:return np.empty(0,np.int64)
        ids=components[x,y]
        xy=p[st,:2]
        # Project observed surfaces into recent coverage grids.
        # Reject an old empty-space claim unless >=2 separate views saw beyond it.
        candidates=np.flatnonzero((h>.18)&(h<2.1))
        points=p[candidates]
        votes=np.zeros(len(points),np.uint8)
        if len(self.history)>=2:
            for stamp,eye,depth in reversed(self.history):
                a,b,r=bins(points-eye)
                votes+=(r>.24)&(r<12.)&(depth[b,a]>r+np.maximum(.24,.03*r))
        seeds=np.zeros(len(h),bool)
        seeds[candidates[votes>=2]]=True
        signs=np.add.reduceat(seeds.astype(np.int32),st)
        # At least three corroborated surface cells per component, or a compact
        # upright return with an apparent body width, including on cold start.
        total=np.bincount(ids,weights=signs,minlength=n+1)
        def bounds(vals):
            low=np.full(n+1,np.inf);high=np.full(n+1,-np.inf)
            np.minimum.at(low,ids,vals);np.maximum.at(high,ids,vals)
            return low,high
        left,right=bounds(xy[:,0]);bottom,top=bounds(xy[:,1])
        width=np.hypot(right-left,top-bottom)
        _,high=bounds(zmax)
        low,_=bounds(np.minimum.reduceat(h,st))
        columns=np.bincount(ids,minlength=n+1)
        # Large walls and narrow posts must not inherit a foreground label
        # from a few contradictory rays on an edge.
        compact=(width>=.17)&(width<=1.04)&(high<2.02)&(low<.57)&(high>1.23)&(columns>=3)
        # Through-beams can straddle slender fixed posts. A coherent footprint
        # must span multiple columns before it can veto structural evidence.
        broad=(width>=.145)&(columns>=3)
        suspect=compact|((total>=3)&broad&(width<=1.40)&(high<2.16))
        suspect[0]=False
        voted=(signs>=2)&(ids!=0)&broad[ids]
        if not suspect.any() and not voted.any():return np.empty(0,np.int64)
        # In a group touching a wall propagate only measured conflicts locally,
        # never to the whole wall. Include lower limbs of the same object.
        mask=np.zeros(shape,bool)
        mask[x,y]=suspect[ids]|voted
        nearby=maximum_filter(mask,3)[x,y]
        use=suspect[ids]|(nearby&(zmax<2.08)&((ids==0)|(width[ids]<1.40)|voted))
        return np.sort(q[use])

    def flagged(self,keys):
        if not len(self.blocked):return np.zeros(len(keys),bool)
        k=keys>>21
        i=np.searchsorted(self.blocked,k)
        return self.blocked[np.minimum(i,len(self.blocked)-1)]==k


