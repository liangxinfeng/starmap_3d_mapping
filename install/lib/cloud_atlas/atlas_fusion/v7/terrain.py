"""Single-level terrain for the *mapping* branch. Preserve raw returns for ray tests."""
import numpy as np
from scipy.spatial import cKDTree
from scipy.ndimage import gaussian_filter,map_coordinates
import pypatchworkpp as pp

HEIGHT=2.50
NOISE=.045

def sensor_height(relative,default=.15):
    # Only fit the low floor band near the sensor. A vertical wall cannot vote alone.
    r2=np.sum(relative[:,:2]**2,axis=1)
    z=relative[(r2>.25**2)&(r2<1.6**2)&(relative[:,2]<-.04)&(relative[:,2]>-.38),2]
    if len(z)<30:return default
    peak=np.histogram(z,bins=17,range=(-.38,-.04))[0].argmax()*.02-.37
    sample=z[np.abs(z-peak)<.055]
    return -float(np.median(sample)) if len(sample)>=25 else default

class FrameGround:
    """Use the official Patchwork++ binding on gravity-aligned XYZ, centred at the LiDAR."""
    def __init__(self,height=.15,radius=16.):
        p=pp.Parameters()
        p.min_range=.25;p.max_range=radius;p.sensor_height=height
        p.enable_RNR=False # No reflectivity channel in the archived XYZ.
        p.th_dist=.045;p.th_seeds=.07;p.verbose=False
        self.filter=pp.patchworkpp(p)
        self.height=height
    def extract(self,relative):
        p=np.zeros((len(relative),4),np.float32)
        p[:,:3]=relative
        self.filter.estimateGround(p)
        ix=self.filter.getGroundIndices().copy().reshape(-1)
        g=relative[ix]
        d=np.linalg.norm(g[:,:2],axis=1)
        keep=np.abs(g[:,2]+self.height)<.065+np.minimum(.11*d,.80)
        return ix[keep]

def cloth(points):
    """CSF for pre-existing PCDs. Limit the native cloth grid before allocation."""
    import CSF
    xyz=np.ascontiguousarray(points,dtype=np.float64)
    if not len(xyz) or not np.isfinite(xyz).all() or np.max(np.ptp(xyz[:,:2],axis=0))>500:
        raise ValueError('CSF input must be one finite tile up to 500 m')
    f=CSF.CSF()
    f.params.cloth_resolution=.30
    f.params.bSloopSmooth=True;f.params.rigidness=2
    f.params.class_threshold=.055;f.params.interations=180
    f.setPointCloud(xyz)
    g=CSF.VecInt();other=CSF.VecInt()
    f.do_filtering(g,other)
    return np.asarray(list(g),np.int64)

class Terrain:
    """Interpolate ground seeds in XY; a floor is accepted only close to measured support."""
    def __init__(self,seeds,step=.15,sigma=.45,reach=2.5):
        seeds=np.asarray(seeds,float)
        if len(seeds)<20 or not np.isfinite(seeds).all():raise ValueError('insufficient terrain support')
        self.step=step
        border=int(np.ceil(reach/step))+3
        self.lo=np.floor(seeds[:,:2].min(0)/step)*step-border*step
        ij=np.rint((seeds[:,:2]-self.lo)/step).astype(int)
        shape=tuple(ij.max(0)+border+1)
        if np.prod(shape)>4_000_000:raise ValueError('terrain needs smaller sections')
        keys=np.ravel_multi_index(ij.T,shape)
        count=np.bincount(keys,minlength=int(np.prod(shape))).reshape(shape)
        base=np.bincount(keys,weights=seeds[:,2],minlength=count.size).reshape(shape)/np.maximum(count,1)
        def blur(x):return gaussian_filter(x.astype(float),sigma/step,mode='constant',truncate=3.)
        ok=count>0
        for _ in range(2):
            w=blur(ok)
            grid=blur(base*ok)/np.maximum(w,1e-12)
            ok &= np.abs(base-grid)<.075
        if ok.sum()<6:raise ValueError('no reliable terrain patch')
        w=blur(ok)
        grid=blur(base*ok)/np.maximum(w,1e-12)
        from scipy.ndimage import distance_transform_edt
        dist,idx=distance_transform_edt(~ok,return_indices=True)
        # Outside the interpolation kernel, extend the last measured terrain, never invent free cells.
        self.grid=np.where(w>.0001,grid,base[tuple(idx)])
        self.distance=dist*step
        self.reach=reach
    def query(self,p):
        ix=((np.asarray(p)[:,:2]-self.lo)/self.step).T
        z=map_coordinates(self.grid,ix,order=1,cval=np.nan)
        distance=map_coordinates(self.distance,ix,order=1,cval=np.inf)
        z[distance>self.reach]=np.nan
        return z

def limit(p,base):
    """Return a 0..2.50 m map. Near-floor negative noise is snapped to the estimated surface."""
    p=np.asarray(p,dtype=np.float32)
    base=np.broadcast_to(np.asarray(base,float),(len(p),))
    h=p[:,2].astype(float)-base
    mask=np.isfinite(p).all(1)&np.isfinite(h)&(h>=-NOISE)&(h<=HEIGHT)
    a=p[mask].copy()
    low=h[mask]<0
    a[low,2]=np.nextafter(np.float32(base[mask][low]),np.float32(np.inf))
    return a,mask



