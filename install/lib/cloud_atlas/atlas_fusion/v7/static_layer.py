"""Time-aware, tiled map builder for deskewed world scans. No control interfaces."""
import numpy as np
from scipy.ndimage import minimum_filter,uniform_filter
from .terrain import limit
from .structures import StructureVotes
from .transient import Foreground
from .near_ground import NearGroundReview
from dufomap import dufomap

RADIUS=15.
TILE=8.
VOXEL=.08
DWELL=3.2
FOREGROUND_DWELL=16.
DT=np.dtype([('key','i8'),('xyz','3f4'),('hits','u2'),('free','u1'),('first','f8'),
             ('last','f8'),('seen_free','f8'),('floor','?'),('stable','?'),
             ('transient','?'),('passes','u1')])

def bins(v):
    x,y,z=v.T
    r=np.hypot(x,y)
    a=np.floor((np.arctan2(y,x)+np.pi)*(120/np.pi)).astype(np.int32)%240
    b=np.clip(np.floor((np.arctan2(z,r)+np.pi/2)*(120/np.pi)).astype(np.int32),0,119)
    return a,b,np.hypot(r,z)

def fine_bins(v):
    x,y,z=v.T
    a=np.floor((np.arctan2(y,x)+np.pi)*(900/np.pi)).astype(np.int32)%1800
    b=np.clip(np.floor((np.arctan2(z,np.hypot(x,y))+np.pi/2)*(900/np.pi)).astype(np.int32),0,899)
    return a,b

class Rays:
    """Occlusion and sparse returns fail closed. Even a high return can occlude."""
    def __init__(self,relative):
        a,b,r=bins(relative)
        depth=np.full((120,240),np.inf)
        use=(r>.18)&(r<35.)
        np.minimum.at(depth,(b[use],a[use]),r[use])
        self.valid=np.isfinite(depth)
        self.coverage=uniform_filter(self.valid.astype(float),3,mode=('constant','wrap'))
        self.support=self.coverage>=.55
        self.near=minimum_filter(depth,3,mode=('constant','wrap'),cval=np.inf)
        # A neighboring ground ray can veto an entire coarse bin. Keep exact
        # angular witnesses as a second test; still require local scan coverage.
        u,w=fine_bins(relative[use])
        self.detail=np.full((900,1800),np.inf,'f')
        np.minimum.at(self.detail,(w,u),r[use].astype('f'))

    def clear(self,relative,stable):
        a,b,r=bins(relative)
        support=(r>.50)&(r<=RADIUS)&self.valid[b,a]&self.support[b,a]
        margin=r+np.maximum(.24,.021*r)
        clear=support&(self.near[b,a]>margin)&(r<8.)
        test=np.flatnonzero(support&~clear)
        if len(test):
            u,w=fine_bins(relative[test])
            near=self.detail[w,u]
            direct=np.isfinite(near)
            # Use the nearest actual return within +/- one fine bin. Any closer
            # endpoint vetoes this observation, including at the azimuth seam.
            for dx,dy in ((-1,0),(1,0),(0,-1),(0,1),(-1,1),(1,1),(-1,-1),(1,-1)):
                near=np.minimum(near,self.detail[np.clip(w+dy,0,899),(u+dx)%1800])
            clear[test]=np.isfinite(near)&(near>margin[test])&((r[test]<8.)|direct|stable[test])
        # At arm's length, a 3x3 angular neighborhood spans only a few cm.
        # Insist on an actual background echo and reject ANY closer return.
        # Do not infer free space from infinite depth (including a blank scan).
        near=self.near[b,a]
        close=(r>.20)&(r<=1.25)&np.isfinite(near)&(near>r+np.maximum(.08,.12*r))
        covered=self.valid[b,a]|(self.coverage[b,a]>.21)|((r<.85)&(self.coverage[b,a]>.10))
        return clear|(close&covered)

def keys(p,size=VOXEL):
    ijk=np.floor(p.astype(float)/size).astype(np.int64)
    if (np.abs(ijk)>=2**20).any():raise ValueError('coordinates outside signed 21-bit range')
    x,y,z=(ijk+2**20).T
    return (x<<42)|(y<<21)|z

def group_points(p,h):
    # One vote per scan per voxel. Use an actual return, never the mean of two surfaces.
    key,ix=np.unique(keys(p),return_index=True)
    ij=np.floor(p[ix,:2]/TILE).astype(np.int32)
    ids=(ij[:,0].astype('i8')<<32)+(ij[:,1].astype('i8')&0xffffffff)
    order=np.argsort(ids,kind='stable')
    groups={}
    if len(order):
        for sub in np.split(order,np.flatnonzero(np.diff(ids[order]))+1):
            groups[tuple(ij[sub[0]])]=(key[sub],p[ix[sub]],h[ix[sub]])
    return groups

class StaticLayer:
    """Only export confirmed observations. The raw/live scan is never edited."""
    def __init__(self,terrain,review=True,max_gap=1.0):
        self.terrain=terrain
        self.tiles={}
        self.stamp=-np.inf
        self.gap=max_gap
        self.removed=self.expired=self.scans=self.confirmed=0
        self.geometry=StructureVotes()
        self.foreground=Foreground()
        self.deferred=self.intermittent=0
        self.early=0
        self.reviewer=dufomap(.10,.15,1,1) if review else None
        self.closed=False
        self.overview=None
        self.ground_review=NearGroundReview()

    def update(self,key,batch,sensor,rays,t):
        old=self.tiles.get(key,np.empty(0,DT))
        expired=(~old['stable'])&(t-old['last']>self.gap*3)
        self.expired+=int(expired.sum())
        if expired.any():old=old[~expired]
        if batch is not None:
            k,xyz,h=batch
            pos=np.searchsorted(old['key'],k)
            found=np.zeros(len(k),bool)
            valid=pos<len(old)
            found[valid]=old['key'][pos[valid]]==k[valid]
            hit=pos[found]
            # Reset a new visit only when rays actually crossed the old
            # foreground, not just because of gaps in a sparse scan.
            returning=hit[old['transient'][hit]&~old['stable'][hit]&
                          ~old['floor'][hit]&(t-old['last'][hit]>1.05)]
            if len(returning):
                # An observed gap at torso height separates the entire
                # unconfirmed column, even for rings above the vertical FOV.
                crossed=returning[old['passes'][returning]>0]
                restart=returning[np.isin(old['key'][returning]>>21,old['key'][crossed]>>21)]
                old['first'][restart]=t
                old['hits'][restart]=0
            old['hits'][hit]=np.minimum(65534,old['hits'][hit])+1
            old['last'][hit]=t
            old['free'][hit]=0
            old['passes'][hit]=0
            # Mixed first voxel at ground level: a shoe must not be promoted
            # by subsequent repeated measurements of the pavement underneath it.
            pavement=found&(h<=.035)
            replace=pos[pavement]
            old['xyz'][replace]=xyz[pavement]
            old['floor'][replace]=True
            add=np.zeros(np.count_nonzero(~found),DT)
            add['xyz']=xyz[~found]
            add['key']=k[~found]
            add['hits']=1
            add['first']=add['last']=t
            add['floor']=h[~found]<=.055
        else:add=np.empty(0,DT)
        remove=self.clear_mask(old,sensor,rays,t)
        stay=old[~remove]
        if len(add):
            a=np.empty(len(stay)+len(add),DT)
            j=np.searchsorted(stay['key'],add['key'])+np.arange(len(add))
            gap=np.ones(len(a),bool);gap[j]=False
            a[j]=add;a[gap]=stay
        else:a=stay
        # Dense mapping must distinguish a moving target from repeated returns
        # in one cell. Keep the sparse archive policy for old keyframe-only data.
        dense=self.gap<=1.
        if dense and len(self.foreground.blocked):
            pending=np.flatnonzero((a['last']==t)&~(a['floor']|a['stable']|a['transient']))
            flagged=pending[self.foreground.flagged(a['key'][pending])]
            a['transient'][flagged]=True
            self.deferred+=len(flagged)
        delay=a['transient']&~a['floor']&((a['last']-a['first']<FOREGROUND_DWELL-.001)|(a['hits']<18))
        structure=(a['hits']>=(5 if dense else 3))&(a['last']-a['first']>=(DWELL if dense else 1.4)-.001)
        structure&=~delay
        promote=~a['stable']&((a['floor']&(a['hits']>=2))|structure)
        if dense and len(self.geometry.ready):
            # Only current, repeated, uncontradicted returns. A geometric
            # vote never revives a removed point or bypasses ray clearing.
            ids=np.flatnonzero(~(a['stable']|promote|a['floor']|delay)&(a['free']==0)&
                (a['last']==t)&(a['hits']>=2)&(t-a['first']>=.18))
            ids=ids[self.geometry.matches(a['key'][ids])]
            promote[ids]=True
            self.early+=len(ids)
        # Complete thin vertical surfaces only inside an already confirmed
        # column. Never let several short-lived candidates confirm each other.
        if dense and len(a):
            mature=structure&~a['floor']&(a['free']==0)&(t-a['last']<=.65)
            weak=~(a['stable']|promote|a['floor']|delay)&(a['free']==0)&(t-a['last']<=1.5)&(a['hits']>=3)&(a['last']-a['first']>=1.399)
            if weak.any() and mature.any():
                # The packed key has 21 low Z bits. Only three cells above
                # or below and the exact same XY cell may supply support.
                k=a['key'][mature];q=a['key'][weak]
                i=np.searchsorted(k,q)
                promote[weak]=(np.abs(k[np.maximum(i-1,0)]-q)<=3)|(np.abs(k[np.minimum(i,len(k)-1)]-q)<=3)
        self.confirmed+=int(promote.sum())
        a['stable'][promote]=True
        if len(a):self.tiles[key]=a
        else:self.tiles.pop(key,None)

    def clear_mask(self,old,sensor,rays,t,*,count=True):
        # Age alone may discard an unconfirmed candidate, never a permanent voxel.
        test=np.flatnonzero((old['last']<t)&~old['floor'])
        free=test[rays.clear(old['xyz'][test]-sensor,old['stable'][test])]
        # Neighboring heights from a thin vertical pole may alternate as scan
        # rings move. A measured surface close to the same column vetoes free.
        if len(free) and self.occupied is not None:
            d=self.occupied.query(old['xyz'][free]*[1.,1.,.32],distance_upper_bound=.11)[0]
            # A shelf above a nearby box should not shield it after removal.
            # Near the scanner use the true 3-D separation, not the elongated
            # protection column used for distant, sparsely sampled poles.
            close=np.sum((old['xyz'][free]-sensor)**2,axis=1)<=1.25**2
            if close.any():
                d[close]=np.inf if self.nearby is None else self.nearby.query(
                    old['xyz'][free[close]],distance_upper_bound=.055)[0]
            free=free[~np.isfinite(d)]
        # Primary removal still requires consecutive confirmations.
        prev=old['free'][free].copy()
        old['free'][test]=0
        old['free'][free]=np.where(t-old['seen_free'][free]<=self.gap,prev+1,1)
        # Secondary rule for alternating scan lines. Only independent positive
        # measurements count. An actual hit or a long time gap resets the vote.
        old['passes'][free]=np.where(t-old['seen_free'][free]<=.95,
                                     np.minimum(old['passes'][free],20)+1,1)
        old['seen_free'][free]=t
        needed=np.where(old['hits']>=12,5,np.where(old['stable'],3,2))
        if len(free):
            near=free[np.sum((old['xyz'][free]-sensor)**2,axis=1)<=2.5**2]
            needed[near]=np.where(old['hits'][near]>=12,3,2)
            close=near[np.sum((old['xyz'][near]-sensor)**2,axis=1)<=1.25**2]
            needed[close]=2
        remove=old['free']>=needed
        if self.gap<=1.:
            extra=free[(old['passes'][free]>=5)&~remove[free]]
            if count:self.intermittent+=int(old['stable'][extra].sum())
            remove[extra]=True
        # Explicit geometric contradictions are required even for old voxels.
        if count:self.removed+=int((remove&old['stable']).sum())
        return remove

    def observe(self,t,sensor,world):
        if self.closed:raise RuntimeError('map already finalized')
        sensor=np.asarray(sensor,dtype=float)
        if sensor.shape!=(3,) or not np.isfinite(sensor).all() or not np.isfinite(t):
            raise ValueError('invalid timestamp or origin')
        if t-self.stamp<.05:return False
        p=np.asarray(world,dtype=np.float32)
        if p.ndim!=2 or p.shape[1]!=3:raise ValueError('expected world XYZ')
        p=p[np.isfinite(p).all(1)]
        r2=np.sum((p-sensor)**2,axis=1)
        p=p[(r2>.18**2)&(r2<35**2)]
        rays=Rays(p-sensor)
        near=p[np.sum((p-sensor)**2,axis=1)<=RADIUS**2]
        base=self.terrain.query(near)
        accepted,ok=limit(near,base)
        from scipy.spatial import cKDTree
        self.last_input=accepted
        structure=accepted[accepted[:,2]-base[ok]>.045]
        self.occupied=cKDTree(structure*[1.,1.,.32]) if len(structure) else None
        nearby=structure[np.sum((structure-sensor)**2,axis=1)<1.32**2]
        self.nearby=cKDTree(nearby) if len(nearby) else None
        groups=group_points(accepted,accepted[:,2]-base[ok])
        if self.gap<=1.:
            self.foreground.observe(t,sensor,groups,rays,bins)
            self.geometry.observe(t,sensor,groups)
        if self.reviewer is not None and len(near):
            pose=np.eye(4);pose[:3,3]=sensor
            self.reviewer.run(near,pose,cloud_transform=False)
        lo=np.floor((sensor[:2]-RADIUS)/TILE).astype(int)
        hi=np.floor((sensor[:2]+RADIUS)/TILE).astype(int)
        for i in range(lo[0],hi[0]+1):
            for j in range(lo[1],hi[1]+1):
                k=(i,j)
                if k in groups or k in self.tiles:self.update(k,groups.get(k),sensor,rays,t)
                if self.overview is not None and k in self.overview.tiles:
                    self.overview.revisit(k,self,sensor,rays,t,groups.get(k))
        self.ground_review.observe(self,sensor,near,rays,t,TILE)
        self.stamp=t;self.scans+=1
        return True

    def snapshot(self):
        return np.concatenate([a['xyz'][a['stable']] for a in self.tiles.values()]+[np.empty((0,3),'f')])

    def active(self,cutoff):
        for k in list(self.tiles):
            a=self.tiles[k]
            keep=a['last']>=cutoff
            if self.overview is not None and not keep.all():
                self.overview.retire(k,a[~keep])
            a=a[keep]
            if len(a):self.tiles[k]=a
            else:del self.tiles[k]
        return np.concatenate([a[a['stable']] for a in self.tiles.values()]+[np.empty(0,DT)])

    def finish(self):
        if self.closed:raise RuntimeError('map already finalized')
        self.closed=True
        a=np.concatenate(list(self.tiles.values())+[np.empty(0,DT)])
        pending=int((~a['stable']).sum())
        a=a[a['stable']]
        flagged=np.zeros(len(a),bool)
        if self.reviewer is not None and len(a):
            self.reviewer.oncePropagateCluster(False,False)
            flagged=np.asarray(self.reviewer.segment(a['xyz'],np.eye(4),cloud_transform=False)).reshape(-1)==1
        # DUFOMap corroborates weak, contradicted structures. Never discard a
        # ground or frequently observed return solely because of a batch label.
        remove=flagged&~a['floor']&(a['free']>=2)&(a['hits']<6)
        self.final=a[~remove]
        xyz=self.final['xyz'].copy()
        z=self.terrain.query(xyz)
        assert np.all((xyz[:,2]>=z)&(xyz[:,2]-z<=2.5))
        return xyz,dict(scans=self.scans,tiles=len(self.tiles),confirmed=self.confirmed,
                        cleared=self.removed,pending=pending,expired=self.expired,structural=self.early,
                        deferred=self.deferred,intermittent=self.intermittent,
                        dufo_flags=int(flagged.sum()),dufo_removed=int(remove.sum()),
                        **self.ground_review.metrics())



