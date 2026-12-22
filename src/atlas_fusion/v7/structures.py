"""Short-view structural evidence in world coordinates. Never synthesize returns."""
import numpy as np
from scipy.spatial import cKDTree

class StructureVotes:
    def __init__(self):
        self.history=[]
        self.ready=np.empty(0,np.int64)

    def observe(self,t,eye,groups):
        self.ready=np.empty(0,np.int64)
        self.history=[row for row in self.history if t-row[0]<=1.6]
        if not groups:return
        # A vote is per column and per scan. Require nearly continuous
        # height support, not a floor and a disconnected ceiling return.
        columns=[];levels=[]
        for k,xyz,h in groups.values():
            use=(h>.075)&(h<2.46)
            columns.append(k[use]>>21)
            levels.append(h[use])
        col=np.concatenate(columns)
        if not len(col):return
        h=np.concatenate(levels)
        start=np.r_[0,np.flatnonzero(np.diff(col))+1]
        col=col[start]
        lo=np.minimum.reduceat(h,start)
        hi=np.maximum.reduceat(h,start)
        bands=np.bitwise_or.reduceat(1<<np.int32(h/.25),start)
        # At least five contiguous quarter-metre bands starting near ground.
        vertical=(lo<.32)&(hi>=1.28)&(((bands&31)==31)|((bands&62)==62))
        if not vertical.any():return
        xy=np.stack((col>>21,col&0x1fffff),axis=1)
        wall=vertical&(hi>=1.83)&((bands&254)==254)
        strong=np.zeros(len(col),bool)
        if wall.any():
            pts=xy[wall]
            # Require other full-height columns more than 32 cm away.
            tree=cKDTree(pts)
            strong[wall]=(tree.query_ball_point(pts,8.,return_length=True)-
                          tree.query_ball_point(pts,4.,return_length=True))>=2
        # Slender, isolated surfaces only. Wider moving clusters, boxes
        # and columns inside a crowd have to wait for ordinary confirmation.
        rod=vertical&~strong
        if rod.any():
            tree=cKDTree(xy[(hi>=.34)&(lo<1.4)])
            q=xy[rod]
            strong[rod]=tree.query_ball_point(q,4.6,return_length=True)==tree.query_ball_point(q,1.9,return_length=True)
        current=np.sort(col[strong])
        if not len(current):return
        n=np.zeros(len(current),np.int32)
        baseline=np.zeros(len(current),bool)
        for stamp,sensor,past in self.history:
            idx=np.minimum(np.searchsorted(past,current),len(past)-1)
            seen=past[idx]==current
            n+=seen
            if t-stamp>=.35 and np.linalg.norm(sensor-eye[:2])>=.23:
                baseline|=seen
        self.ready=current[(n>=2)&baseline]
        self.history.append((t,eye[:2].copy(),current))

    def matches(self,keys):
        ix=np.searchsorted(self.ready,keys>>21)
        return self.ready[np.minimum(ix,len(self.ready)-1)]==(keys>>21)


