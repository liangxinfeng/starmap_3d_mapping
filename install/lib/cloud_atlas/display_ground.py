"""Terrain-aware filtering of immutable 3-D display samples only."""
import numpy as np
try:
    from scipy.spatial import cKDTree
except ImportError:
    cKDTree=None

# The Airy mounting height is the prior, not a fixed map-frame Z cutoff.
_EYE = .17
_BAND = .039


def _two_levels(points, origin, plane):
    """Resolve a plate or low shelf superposed on the local floor.

    Select the lower, physically plausible support only when there are two
    distinct horizontal layers. An isolated curb or a sparse second return
    is never a substitute for a measured ground plane.
    """
    if len(points)<64:return plane
    # Avoid aliasing alternate scan channels if the live decimator was even.
    sample=points if len(points)<=8009 else points[np.arange(8009)*len(points)//8009]
    x,y,z=(sample-origin).T
    d2=x*x+y*y
    near=(d2>.09)&(d2<2.25)&(z>-.30)&(z<-.01)
    if near.sum()<36:return plane
    x,y,z=x[near],y[near],z[near]
    # First compensate the measured grade. If the initial fit was in
    # between the two bands, allow a horizontal hypothesis as well.
    slopes=[plane[:2]]
    suspect=-plane[2]<.145
    if suspect:
        # Parallel layers share a grade, even if a single plane fitted
        # through both ended at the wrong elevation.
        use=(z>-.245)&(z<-.035)
        A=np.column_stack((x[use],y[use],np.ones(int(use.sum()))))
        try:
            slope=np.linalg.lstsq(A,z[use],rcond=None)[0][:2]
            if np.hypot(*slope)<.13:slopes.append(slope)
        except np.linalg.LinAlgError:pass
        slopes.append((0.,0.))
    for a,b in slopes:
        h=-z+a*x+b*y
        hist=np.bincount((h*100+.5).astype('i4').clip(0,34),minlength=35)
        score=hist[1:-1]+hist[2:]+hist[:-2]
        lower=14+np.argmax(score[13:19])
        upper=3+np.argmax(score[2:lower-6])
        l=score[lower-1];u=score[upper-1]
        valley=score[upper+1:lower-2].min()
        if l<max(16,.1*len(h)) or u<max(12,.10*len(h)):continue
        if valley>min(l,u)*(.92 if suspect else .65):continue
        estimate=np.array([a,b,-lower*.01])
        for radius,band in ((1.45,.027),(1.5,.023),(1.5,.022)):
            e=z-(x*estimate[0]+y*estimate[1]+estimate[2])
            use=(np.abs(e)<band)&(x*x+y*y<radius*radius)
            n=int(use.sum())
            if n<max(15,.1*len(h)):break
            A=np.column_stack((x[use],y[use],np.ones(n)))
            try:
                candidate,_,_,s=np.linalg.lstsq(A,z[use],rcond=None)
            except np.linalg.LinAlgError:break
            if s[-1]<.08*s[0] or not .14<-candidate[2]<.195 or np.hypot(*candidate[:2])>.13:break
            estimate=candidate
        else:
            # Both peaks must remain visible after refitting the slope.
            e=z-(x*estimate[0]+y*estimate[1]+estimate[2])
            if np.count_nonzero(np.abs(e)<.020)<max(16,.15*len(h)):continue
            if np.count_nonzero((e>.047)&(e<.118))<max(12,.12*len(h)):continue
            if abs(plane[2]-estimate[2])>.007 or np.hypot(*(plane[:2]-estimate[:2]))>.006:
                return estimate
    return plane


def _local_floor(points, origin):
    """Estimate the local plane from a bounded sample of a gravity-aligned scan."""
    sample = points[::max(1, (len(points) + 7999) // 8000)]
    x, y, z = (sample - origin).T
    d2 = x*x + y*y
    plane = np.array([0., 0., -_EYE])
    # Begin near the wheels. Refine over a wider footprint for stable tilt.
    # Reject wall-like and one-dimensional support, including single poles.
    for limit, tolerance in ((1.2, .15), (1., .035), (1.4, .027), (2.5, .026), (7., .025)):
        err = z - (x*plane[0] + y*plane[1] + plane[2])
        use = (d2 > .09) & (d2 < limit*limit) & (np.abs(err) < tolerance)
        count = int(use.sum())
        if count < 24:
            break
        a = np.column_stack((x[use], y[use], np.ones(count)))
        try:
            coeff, _, _, s = np.linalg.lstsq(a, z[use], rcond=None)
        except np.linalg.LinAlgError:
            break
        if (s[-1] < .08*s[0] or not .125 < -coeff[2] < .215
                or np.hypot(*coeff[:2]) > .13):
            break
        plane = coeff
    plane=_two_levels(points,origin,plane)
    if np.hypot(*plane[:2]) < .0015:
        plane[:2] = 0.
    return plane.astype(np.float32)


def _plane_z(points, pos, plane):
    a, b, h = plane
    if a == b == 0:
        return pos[2] + h
    return pos[2] + h + (points[:, 0]-pos[0])*a + (points[:, 1]-pos[1])*b


def _scan_floor(points,pos,plane):
    # The grade below the wheels may flatten farther out. Choose a reference
    # with support over the entire footprint, then fit each local residual.
    if np.hypot(*plane[:2])>.006 and len(points)>500:
        x,y,z=(points[::max(1,len(points)//4093)]-pos).T
        slope=x*plane[0]+y*plane[1]
        err=z-plane[2]
        full=np.count_nonzero(np.abs(err-slope)<.035)
        half=np.count_nonzero(np.abs(err-.5*slope)<.035)
        flat=np.count_nonzero(np.abs(err)<.035)
        if max(half,flat)>max(50,full*1.25):
            plane=plane.copy()
            plane[:2]*=.5 if half>=flat else 0
    return _plane_z(points,pos,plane)


def _key(x, y):
    return (x.astype(np.int64) << 32) | (y.astype(np.int64) & 0xffffffff)


def _path_floor(points, trail, pos, plane):
    """Anchor old map sectors to the heights measured along the robot path.

    Use a single plane if it agrees with the whole path. For long runs with
    vertical drift only index visited tiles. Work and memory stay bounded by
    display samples and the capped path sample, never by the map's XY span.
    """
    path = trail[::max(1, (len(trail)+4095)//4096)]
    if not len(path) or np.max(np.abs(path[:, 2]+plane[2]-_plane_z(path, pos, plane))) < .024:
        return _plane_z(points, pos, plane)
    if np.ptp(path[:, 2]) < .028:
        return np.median(path[:, 2]) + plane[2]
    # Interpolate trajectory height in a sparse 2 m grid. Nearby poses
    # determine the local grade. Do not extend it across unsupported tiles.
    x, y, z = path.astype(float).T
    offsets = np.arange(-1, 2)
    ix = np.floor(x[:, None]/2) + np.repeat(offsets, 3)
    iy = np.floor(y[:, None]/2) + np.tile(offsets, 3)
    keys, bins = np.unique(_key(ix, iy).ravel(), return_inverse=True)
    dx = (x[:, None] - (2*ix + 1)).ravel()
    dy = (y[:, None] - (2*iy + 1)).ravel()
    dz = np.repeat(z, 9)
    weight = 1. / (.6 + dx*dx + dy*dy)
    total = np.bincount(bins, weight)
    def mean(v):
        return np.bincount(bins, weight*v)/total
    mx, my, mz = mean(dx), mean(dy), mean(dz)
    xx, yy, xy = mean(dx*dx)-mx*mx+.05, mean(dy*dy)-my*my+.05, mean(dx*dy)-mx*my
    xz, yz = mean(dx*dz)-mx*mz, mean(dy*dz)-my*mz
    det = xx*yy - xy*xy
    a, b = (yy*xz - xy*yz)/det, (xx*yz - xy*xz)/det
    valid = (a*a + b*b < .13**2) & (mean(dz*dz)-mz*mz-a*xz-b*yz < .04**2)
    base = np.where(valid, mz - a*mx - b*my + plane[2], np.nan)
    # Only near-floor returns need a sparse lookup. The margin includes the
    # maximum allowed grade across one tile, plus the display tolerance.
    near = np.flatnonzero((points[:, 2] >= z.min()+plane[2]-.42)
                          & (points[:, 2] <= z.max()+plane[2]+.42))
    x, y = points[near, 0], points[near, 1]
    ix, iy = np.floor(x/2), np.floor(y/2)
    query = _key(ix, iy)
    # Direct lookup is fast for rooms. A 17 km sparse route must not
    # allocate a bounding rectangle, even when it traverses the origin.
    xx0, yy0 = int(ix.min(initial=0)), int(iy.min(initial=0))
    width = int(ix.max(initial=0)) - xx0 + 1
    height = int(iy.max(initial=0)) - yy0 + 1
    if width*height < 32768:
        lookup = np.zeros((height,width), dtype=np.int32)
        j, k = (keys >> 32)-xx0, keys.astype(np.int32).astype(np.int64)-yy0
        inside = (j>=0)&(j<width)&(k>=0)&(k<height)
        lookup[k[inside],j[inside]] = np.flatnonzero(inside)
        idx = lookup[(iy-yy0).astype('i4'), (ix-xx0).astype('i4')]
    else:
        idx = np.searchsorted(keys, query).clip(max=len(keys)-1)
    z = base[idx] + a[idx]*(x-2*ix-1) + b[idx]*(y-2*iy-1)
    result = np.full(len(points), np.nan, np.float32)
    result[near] = np.where(keys[idx] == query, z, np.nan)
    return result


def _refine(cloud, floor, history, protrusion=None):
    """Fit local residual planes to horizontally distributed floor returns.

    The trajectory or sensor plane seeds the fit. Each 1 m tile chooses
    one near-floor depth mode. A higher or lower parallel surface can join
    only across a smooth boundary to an already supported neighbour.
    """
    dz = cloud[:,2] - floor
    ground = np.abs(dz) <= _BAND
    # Bound fitting work independently of scan density. Unmodelled areas
    # are left visible, and no range image or 2-D occupancy value is used.
    cap=22001 if history else 18013
    if len(dz)>cap:
        # Regular strides alias the interleaved laser channels.
        sample=np.arange(cap)*len(dz)//cap
        near=sample[np.abs(dz[sample])<.164]
    else:near=np.flatnonzero(np.abs(dz)<.164)
    if len(near)<12:
        return ground
    x,y = cloud[near,0],cloud[near,1]
    ix,iy = np.floor(x).astype('i4'),np.floor(y).astype('i4')
    x0,y0=int(ix.min()),int(iy.min())
    w,h=int(ix.max())-x0+1,int(iy.max())-y0+1
    dense=w*h<=4096
    if dense:
        ids=(iy-y0)*w+ix-x0;n=w*h
    else:
        # Compact indices for occupied sectors only. No dimensions depend
        # on the full metric extent of a large workspace.
        unique,ids=np.unique(_key(ix,iy),return_inverse=True)
        ids=ids.ravel();n=len(unique)
        if n*5>len(ids):
            return ground
    fx=x-ix-.5;fy=y-iy-.5
    err=dz[near]
    bins=(err*50+8.5).astype('i4').clip(0,16)
    hist=np.bincount(ids*17+bins,minlength=n*17).reshape(-1,17)
    # Slightly prefer the anchor at a wall or object boundary.
    score=hist*2
    score[:,1:]+=hist[:,:-1]
    score[:,:-1]+=hist[:,1:]
    mode=(score.argmax(1)-8)*.02
    core=score[:,7:10].argmax(1)+7
    central=score[np.arange(n),core]
    mode=np.where(central>.9*score.max(1),(core-8)*.02,mode)
    ok=np.abs(err-mode[ids])<.029
    ids=ids[ok];fx,fy,err=fx[ok],fy[ok],err[ok]
    count=np.bincount(ids,minlength=n)
    inv=1./np.maximum(count,1)
    def mean(q):
        return np.bincount(ids,q,minlength=n)*inv
    u,v,r=mean(fx),mean(fy),mean(err)
    xx=mean(fx*fx)-u*u; yy=mean(fy*fy)-v*v
    xy=mean(fx*fy)-u*v
    xz=mean(fx*err)-u*r; yz=mean(fy*err)-v*r
    # Reject line-like and compact features such as wall feet and chair legs.
    ok=(count>=7)&(xx*yy-xy*xy>.008*(xx+yy))
    xx+=.006;yy+=.006
    det=xx*yy-xy*xy
    a=(yy*xz-xy*yz)/det
    b=(xx*yz-xy*xz)/det
    c=r-u*a-v*b
    ok&=(a*a+b*b<.135**2)&(mean(err*err)-r*r-a*xz-b*yz < .017**2)
    use=ok&(np.abs(c)<.030)
    # Propagate only across continuous fitted boundaries. A 6.5 cm curb
    # or platform cannot seed a patch by its number of returns alone.
    if np.any(ok&~use) and np.any(use):
        if dense:
            mesh=np.arange(n).reshape(h,w)
            links=((mesh[:,:-1].ravel(),mesh[:,1:].ravel(),a),
                   (mesh[:-1].ravel(),mesh[1:].ravel(),b))
        else:
            links=[]
            for offset,slope in ((1<<32,a),(1,b)):
                target=unique+offset
                nxt=np.searchsorted(unique,target).clip(max=n-1)
                left=np.flatnonzero(unique[nxt]==target)
                links.append((left,nxt[left],slope))
        edges=[]
        for i,j,slope in links:
            valid=ok[i]&ok[j]&(np.abs(c[j]-c[i]-.5*(slope[i]+slope[j]))<.027)
            edges.append((i[valid],j[valid]))
        for _ in range(9):
            old=use.copy()
            for i,j in edges:
                use[i]|=old[j];use[j]|=old[i]
            if np.array_equal(use,old):break
        # A missing patch surrounded by mutually consistent predictions
        # inherits the surrounding plane once. Never propagate an inferred
        # surface to another missing patch.
        if dense and not np.all(use):
            vote=np.zeros((5,n))
            for i,j,slope in links:
                for src,dst,sign in ((i,j,1),(j,i,-1)):
                    fill=use[src]&~use[dst]
                    src,dst=src[fill],dst[fill]
                    z=c[src]+sign*slope[src]
                    vote[0,dst]+=1;vote[1,dst]+=a[src];vote[2,dst]+=b[src]
                    vote[3,dst]+=z;vote[4,dst]+=z*z
            v=vote[1:]/np.maximum(vote[0],1)
            fill=(vote[0]>=2)&(v[3]-v[2]*v[2]<.010**2)
            a[fill],b[fill],c[fill]=v[:3,fill]
            use|=fill
    if not np.any(use):return ground
    # Only evaluate points whose label can change under the possible range
    # of corrections. Avoid a second pass over the full displayed floor.
    bound=float((np.abs(c[use])+.5*(np.abs(a[use])+np.abs(b[use]))).max())
    distance=np.abs(dz)
    near=np.flatnonzero((distance>=.039-bound)&(distance<.052+bound))
    if not len(near):return ground
    x,y=cloud[near,0],cloud[near,1]
    ix,iy=np.floor(x).astype('i4'),np.floor(y).astype('i4')
    if dense:
        assigned=(ix>=x0)&(ix<x0+w)&(iy>=y0)&(iy<y0+h)
        lookup=((iy-y0)*w+ix-x0).clip(0,n-1)
    else:
        keys=_key(ix,iy)
        lookup=np.searchsorted(unique,keys).clip(max=n-1)
        assigned=unique[lookup]==keys
    # A wider lower than upper tolerance hides grazing returns while
    # protecting low objects and measured depressions.
    err=dz[near]-c[lookup]-a[lookup]*(x-ix-.5)-b[lookup]*(y-iy-.5)
    ground[near]=np.where(assigned&use[lookup],(err>=-.052)&(err<=.045),ground[near])
    if protrusion is not None:
        protrusion[near]=assigned&use[lookup]&(err>.054)
    return ground


class _Route:
    def __init__(self,trail):
        self.source=trail
        self.path=trail[::max(1,(len(trail)+4095)//4096)]
        self.tree=None

    def nearest_z(self,xy):
        # Only the changing boundary, never the full map. Reuse the index
        # through all scan refreshes until the path itself is replaced.
        if cKDTree is not None:
            if self.tree is None:self.tree=cKDTree(self.path[:,:2],leafsize=12)
            return self.path[self.tree.query(xy)[1],2]
        z=np.empty(len(xy),'f4')
        for i in range(0,len(xy),128):
            d=xy[i:i+128,None,:]-self.path[None,:,:2]
            z[i:i+128]=self.path[np.einsum('ijk,ijk->ij',d,d).argmin(1),2]
        return z


def _mask(cloud,pos,plane,route):
    if route is None:
        return _refine(cloud,_scan_floor(cloud,pos,plane),False)
    path=route.path
    base=_path_floor(cloud,path,pos,plane)
    if not len(path):return _refine(cloud,base,True)
    legacy=np.abs(cloud[:,2]-base)<=_BAND
    if (np.ptp(path[:,2])<.23 and np.ndim(base)>0 and
        (np.hypot(*plane[:2])<.009 or np.max(np.abs(path[:,2]+plane[2]-_plane_z(path,pos,plane)))>=.024)):
        # Use a common reference when wheel heights oscillate on a level
        # floor. The actual elevations come from local return surfaces.
        base=np.median(path[:,2])+plane[2]
    protrusion=np.zeros(len(cloud),bool)
    updated=_refine(cloud,base,True,protrusion)
    # Correct only when terrain and trajectory both support the change.
    # Protect returns above the wheel-level band and measured depressions.
    edge=np.flatnonzero(legacy!=updated)
    if len(edge):
        height=cloud[edge,2]-route.nearest_z(cloud[edge,:2])-plane[2]
        near=(height>=-.055)&(height<=.053)
        # If the local fit exposes an apparent protrusion, require a
        # stronger prior to keep treating it as ground.
        near&=~protrusion[edge] | (height<.034)
        legacy[edge]=near
    return legacy


def ground_mask(cloud, scan, trail=None):
    """True means hidden floor. A trail selects historical-map mode."""
    return _mask(cloud,scan.pos,_local_floor(scan.cloud,scan.pos),None if trail is None else _Route(trail))


class _Layer:
    """Keep just one immutable input/output pair per layer, across repaints."""
    def __init__(self, scene, delegate, history):
        self.scene, self.delegate, self.history = scene, delegate, history
        self.reset()

    def reset(self):
        self.source = self.visible = self.epoch = self.trail = None
        self.scan = self.mask = self.dynamic = self.origin = None
        self.plane = None
        self.route = None

    def draw(self, painter, cloud, mode, where, *args):
        f = self.scene.f
        ui = self.scene.window_ui
        # After save the feed stops and the final sample replaces the live
        # map. Keep filtering that frozen map, never the idle sensor preview.
        if not (f.active or ui.finishing or (self.history and getattr(ui, 'frozen', False))) or not len(cloud):
            self.reset()
            return self.delegate.draw(painter, cloud, mode, where, *args)
        trail=f.trail if self.history else None
        scan=f.scan
        refresh=self.source is not cloud or self.epoch is not f.epoch or self.trail is not trail
        if refresh or (self.history and self.scan is not scan):
            samples=scan.cloud if self.history else cloud
            origin=scan.pos if self.history else where
            record=getattr(self.scene,'_terrain_fit',None)
            if record is None or record[0] is not samples or record[1] is not origin:
                record=(samples,origin,_local_floor(samples,origin))
                self.scene._terrain_fit=record
            plane=record[2]
            if not refresh:
                # A better ground observation while stationary may also
                # invalidate the cached classification of the last map.
                self.scan=scan
                refresh=(abs(float(origin[2]+plane[2]-self.origin[2]-self.plane[2]))>.009 or
                         np.hypot(*(origin[:2]-self.origin[:2]))>.7 or
                         np.hypot(*(plane[:2]-self.plane[:2]))>.006)
        if refresh:
            if self.history and self.trail is not trail:self.route=_Route(trail)
            self.mask=_mask(cloud,origin,plane,self.route)
            self.trail,self.scan,self.origin,self.plane=trail,scan,origin,plane
            self.source, self.epoch = cloud, f.epoch
        snap=getattr(f,'dynamic_snapshot',None) if self.history and f.active and getattr(self.scene,'clean',True) else None
        if snap is not None and (snap.cloud is not cloud or snap.keep.shape!=(len(cloud),) or snap.keep.dtype!=np.bool_):
            snap=None
        if refresh or self.dynamic is not snap:
            self.dynamic=snap
            keep=~self.mask if snap is None else snap.keep & ~self.mask
            self.visible=cloud if keep.all() else cloud[keep]
        return self.delegate.draw(painter, self.visible, mode, where, *args)


def install_ground_filter(scene):
    if not isinstance(scene.live_layer, _Layer):
        scene.live_layer = _Layer(scene, scene.live_layer, False)
        scene.map_layer = _Layer(scene, scene.map_layer, True)
