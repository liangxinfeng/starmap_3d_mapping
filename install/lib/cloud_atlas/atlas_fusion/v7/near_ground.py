"""Secondary review of isolated protected returns in the confirmed mapping layers."""
import numpy as np
from scipy.spatial import cKDTree

RANGE=2.5
LINK=.14
MAX_CELLS=6
MAX_SPAN=.20
SUPPORT=.30
REQUIRED=5


def components(xyz,possible):
    """Follow every 14 cm link, including across tiles and between layers.

    An end of a threshold must never qualify on its own. A component touching
    any ineligible voxel fails as a whole. Bound each query even on dense walls.
    """
    ids=np.flatnonzero(possible)
    if not len(ids):return
    tree=cKDTree(xyz[:,:2])
    _,nbr=tree.query(xyz[ids,:2],k=MAX_CELLS+1,distance_upper_bound=LINK)
    small=nbr[:,-1]==len(xyz)
    graph=dict(zip(ids[small],nbr[small,:-1]))
    seen=set()
    for start in graph:
        if start in seen:continue
        group={start}
        todo=[start]
        while todo:
            row=graph.get(todo.pop())
            if row is None:break
            extra=set(row[row<len(xyz)])-group
            group.update(extra)
            if len(group)>MAX_CELLS:break
            todo.extend(extra)
        else:
            pts=xyz[list(group)]
            delta=pts[:,None,:2]-pts[None,:,:2]
            if np.max(np.sum(delta**2,axis=2))<MAX_SPAN**2 and np.ptp(pts[:,2])<=.06:
                yield np.array(sorted(group))
        seen.update(group)


def reference(samples,targets,base):
    """Nine distinct horizontal samples around each old position, in metres."""
    result=np.full(len(targets),np.nan)
    ground=samples[np.abs(samples[:,2]-base)<=.055]
    if len(ground)<9:return result
    xy=np.floor(ground[:,:2].astype(float)/.05).astype(np.int64)
    _,idx=np.unique((xy[:,0]<<32)|(xy[:,1]&0xffffffff),return_index=True)
    ground=ground[idx]
    if len(ground)<9:return result
    d,j=cKDTree(ground[:,:2]).query(targets[:,:2],k=9)
    z=ground[j,2]
    median=np.median(z,axis=1)
    ok=(d[:,-1]<=SUPPORT)&(np.std(z,axis=1)<.025)&(np.abs(median-base)<.04)
    result[ok]=median[ok]
    return result


class NearGroundReview:
    def __init__(self):
        # Only groups that passed the most recent scan retain votes.
        self.votes={}
        self.rebased=0
        self.removed=self.history_removed=0

    def metrics(self):
        return dict(near_ground_removed=self.removed,near_ground_history_removed=self.history_removed)

    def observe(self,layer,sensor,scan,rays,t,tile):
        previous,self.votes=self.votes,{}
        if layer.gap>1. or not len(scan):return
        stores=[layer.tiles]
        if layer.overview is not None:
            stores.append(layer.overview.tiles)
            if layer.overview.rebased!=self.rebased:
                self.rebased=layer.overview.rebased
                previous={}
        # Use terrain under the scanner, independently checked against local
        # samples. Terrain at the suspect voxel may itself be biased upward.
        base=layer.terrain.query(sensor[None])[0]
        if not np.isfinite(base):return
        reach=RANGE+max(SUPPORT,MAX_SPAN+LINK)
        lo=np.floor((sensor[:2]-reach)/tile).astype(int)
        hi=np.floor((sensor[:2]+reach)/tile).astype(int)
        parts=[]
        eligible=False
        for store in stores:
            for i in range(lo[0],hi[0]+1):
                for j in range(lo[1],hi[1]+1):
                    a=store.get((i,j))
                    if a is None:continue
                    x,y,z=a['xyz'].T
                    idx=np.flatnonzero((np.abs(x-sensor[0])<=reach)&(np.abs(y-sensor[1])<=reach))
                    if not len(idx):continue
                    parts.append((store,(i,j),idx))
                    if not eligible:
                        h=z[idx]-base
                        eligible=np.any((h>.08)&(h<=.24)&a['stable'][idx]&a['floor'][idx]&(a['last'][idx]<t))
        if not eligible:return
        cells=np.concatenate([store[k][idx] for store,k,idx in parts])
        q=cells['xyz']
        heights=q[:,2]-base
        objects=np.flatnonzero(heights>.08)
        xyz=q[objects]
        possible=(cells['stable'][objects]&cells['floor'][objects]&(cells['last'][objects]<t)
                  &(heights[objects]<=.24)&(np.sum((xyz[:,:2]-sensor[:2])**2,axis=1)<=RANGE**2))
        if not possible.any():return
        # A current hit anywhere in the same voxel vetoes historical removal,
        # even across its diagonal. Also check unfiltered, unsnapped returns.
        current=cells['key'][cells['last']==t]
        if len(current):possible&=~np.isin(cells['key'][objects],current)
        groups=[objects[g] for g in components(xyz,possible)]
        if not groups:return
        candidates=np.concatenate(groups)
        targets=q[candidates]
        clear=rays.clear(targets-sensor,cells['stable'][candidates])
        if not clear.any():return
        near=scan[(np.abs(scan[:,0]-sensor[0])<=reach)&(np.abs(scan[:,1]-sensor[1])<=reach)]
        if len(near):
            clear&=cKDTree(near).query(targets)[0]>.08
        # Stable measured floor spans blind spots. When the original terrain
        # is wrong, require independent support from this raw scan instead.
        floor=reference(q[cells['stable']&cells['floor']],targets,base)
        model=layer.terrain.query(targets)
        retry=~np.isfinite(floor)|(np.abs(model-floor)>.04)
        if retry.any():floor[retry]=reference(near,targets[retry],base)
        h=targets[:,2]-floor
        clear&=np.isfinite(model)&(h>.08)&(h<=.20)
        remove=np.zeros(len(cells),bool)
        start=0
        for g in groups:
            sl=slice(start,start+len(g))
            start+=len(g)
            # Lower neighbours can veto an entire group but are never removed
            # by this rule. Group membership must be unchanged across scans.
            above=h[sl]>.12
            if not clear[sl].all() or not above.any():continue
            identity=tuple(sorted(zip(cells['key'][g],above)))
            last,count=previous.get(identity,(-np.inf,0))
            if t-last>.75:count=0
            if t-last>=.15:last,count=t,count+1
            if count<REQUIRED:self.votes[identity]=(last,count)
            else:remove[g[above]]=True
        if not remove.any():return
        start=0
        for store,k,idx in parts:
            deleted=idx[remove[start:start+len(idx)]]
            start+=len(idx)
            if not len(deleted):continue
            if store is layer.tiles:
                self.removed+=len(deleted)
                layer.removed+=len(deleted)
            else:self.history_removed+=len(deleted)
            a=store[k]
            if len(deleted)==len(a):del store[k]
            else:store[k]=np.delete(a,deleted)


