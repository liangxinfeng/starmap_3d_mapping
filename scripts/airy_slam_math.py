"""ROS-independent 3D registration and sparse SE(3) graph optimization.

Architecture inspired by combination_slam; original implementation for the
AIRY ROS2 integration. Uses existing SciPy, not the ROS1/GTSAM backend.
All transforms are T_parent_child, points are row vectors in child coordinates.
"""
import math
import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation
from scipy.optimize import least_squares
from scipy.sparse import lil_matrix

def inverse(t):
    r=np.eye(4);r[:3,:3]=t[:3,:3].T;r[:3,3]=-r[:3,:3]@t[:3,3];return r

def transform(points,t):return np.asarray(points)@t[:3,:3].T+t[:3,3]

def pose(x=0.,y=0.,z=0.,yaw=0.):
    t=np.eye(4);t[:3,:3]=Rotation.from_euler('z',yaw).as_matrix();t[:3,3]=[x,y,z];return t

def distance(a,b):
    d=inverse(a)@b
    return float(np.linalg.norm(d[:3,3])),float(np.linalg.norm(Rotation.from_matrix(d[:3,:3]).as_rotvec()))

def voxel(points,size=.18,limit=12000):
    a=np.asarray(points,dtype=float).reshape(-1,3);a=a[np.isfinite(a).all(axis=1)]
    if not len(a):return a.astype(np.float32)
    _,ix=np.unique(np.floor(a/size).astype(np.int64),axis=0,return_index=True)
    a=a[np.sort(ix)]
    if limit and len(a)>limit:a=a[np.linspace(0,len(a)-1,limit,dtype=int)]
    return a.astype(np.float32)

def level_frame(imu_pose,imu_points):
    yaw=math.atan2(imu_pose[1,0],imu_pose[0,0])
    heading=pose(*imu_pose[:3,3],yaw)
    leveled=inverse(heading)@imu_pose
    return heading,transform(imu_points,leveled),leveled

def descriptor(points,rings=20,sectors=60,radius=40.):
    """Polar maximum-height descriptor on gravity-levelled keyframe points."""
    p=np.asarray(points);out=np.zeros((rings,sectors),dtype=np.float32)
    if not len(p):return out
    r=np.linalg.norm(p[:,:2],axis=1);valid=(r>.4)&(r<radius)&(p[:,2]>-2)&(p[:,2]<5)
    p=p[valid];r=r[valid]
    ri=np.minimum(rings-1,(r/radius*rings).astype(int))
    si=((np.arctan2(p[:,1],p[:,0])+2*np.pi)%(2*np.pi)/(2*np.pi)*sectors).astype(int)
    np.maximum.at(out,(ri,si),np.maximum(.01,p[:,2]+2.))
    return out

def compare_descriptor(reference,query):
    best=(2.,0.)
    for shift in range(reference.shape[1]):
        q=np.roll(query,shift,axis=1);norm=np.linalg.norm(reference,axis=0)*np.linalg.norm(q,axis=0)
        valid=norm>1e-8
        if valid.sum()<6:continue
        score=1-float(np.mean(np.sum(reference[:,valid]*q[:,valid],axis=0)/norm[valid]))
        # Penalize matching only a tiny overlapping angular sector.
        score+=.15*(1-valid.sum()/max(1,np.count_nonzero(np.linalg.norm(reference,axis=0)+np.linalg.norm(q,axis=0))))
        if score<best[0]:best=(score,shift*2*np.pi/reference.shape[1])
    return best

def _fit(source,target):
    a=source.mean(axis=0);b=target.mean(axis=0)
    u,_,vt=np.linalg.svd((source-a).T@(target-b));r=vt.T@u.T
    if np.linalg.det(r)<0:vt[-1]*=-1;r=vt.T@u.T
    t=np.eye(4);t[:3,:3]=r;t[:3,3]=b-r@a;return t

def register(source,target,initial=None,max_distance=1.,iterations=35):
    """Bounded coarse-to-fine trimmed ICP, with overlap and observability gates."""
    src=voxel(source,.20,5000);dst=voxel(target,.20,18000)
    t=np.eye(4) if initial is None else np.array(initial,copy=True)
    failure=dict(ok=False,rmse=99.,overlap=0.,condition=0.)
    if min(len(src),len(dst))<80:return t,failure
    tree=cKDTree(dst)
    for radius in [max_distance,.45]:
        for _ in range(iterations):
            moved=transform(src,t);d,ix=tree.query(moved,workers=1);mask=d<radius
            if mask.sum()<60:return t,failure
            cutoff=np.quantile(d[mask],.85);mask&=d<=cutoff
            delta=_fit(moved[mask],dst[ix[mask]]);t=delta@t
            if distance(np.eye(4),delta)[0]<.001 and distance(np.eye(4),delta)[1]<.0005:break
    moved=transform(src,t);d,ix=tree.query(moved,workers=1);mask=d<.35
    overlap=float(mask.mean());rmse=float(np.sqrt(np.mean(d[mask]**2))) if mask.any() else 99.
    # Point-to-plane information detects a lone plane / featureless corridor.
    matches=dst[ix[mask]][::max(1,int(mask.sum())//300)]
    condition=0.
    if len(matches)>=60:
        _,neighbors=tree.query(matches,k=12,workers=1)
        patches=dst[neighbors];center=patches-patches.mean(axis=1,keepdims=True)
        _,vectors=np.linalg.eigh(np.einsum('nki,nkj->nij',center,center));normals=vectors[:,:,0]
        j=np.column_stack([normals,np.cross(matches-matches.mean(axis=0),normals)])
        j/=np.maximum(np.linalg.norm(j,axis=0),1e-6)
        values=np.linalg.eigvalsh(j.T@j);condition=float(values[0]/max(values[-1],1e-9))
    good=overlap>=.60 and rmse<=.18 and condition>=.001
    return t,dict(ok=bool(good),rmse=rmse,overlap=overlap,condition=condition)

def optimize_graph(poses,edges,max_evaluations=45):
    """Fix first pose as gauge; sparse robust nonlinear SE(3) least squares."""
    if len(poses)<2:return [p.copy() for p in poses],dict(accepted=True,before=0.,after=0.)
    anchor=poses[0].copy();n=len(poses)
    def pack(t):return np.r_[t[:3,3],Rotation.from_matrix(t[:3,:3]).as_rotvec()]
    def unpack(x):
        ts=[anchor]
        for v in x.reshape(-1,6):
            t=np.eye(4);t[:3,3]=v[:3];t[:3,:3]=Rotation.from_rotvec(v[3:]).as_matrix();ts.append(t)
        return ts
    def residual(x):
        ts=unpack(x);r=[]
        for e in edges:
            error=inverse(e['measurement'])@inverse(ts[e['i']])@ts[e['j']]
            r.extend(np.r_[error[:3,3]/e['sigma_t'],Rotation.from_matrix(error[:3,:3]).as_rotvec()/e['sigma_r']])
        return np.array(r)
    pattern=lil_matrix((6*len(edges),6*(n-1)),dtype=int)
    for k,e in enumerate(edges):
        for node in [e['i'],e['j']]:
            if node:pattern[k*6:(k+1)*6,(node-1)*6:node*6]=1
    x=np.concatenate([pack(t) for t in poses[1:]]);before=float(np.sum(residual(x)**2))
    fit=least_squares(residual,x,jac_sparsity=pattern.tocsr(),loss='soft_l1',f_scale=2.,max_nfev=max_evaluations,ftol=1e-4,xtol=1e-4,gtol=1e-4)
    after=float(np.sum(residual(fit.x)**2));accepted=bool(np.isfinite(fit.x).all() and after<=before+1e-6)
    return (unpack(fit.x) if accepted else poses),dict(accepted=accepted,before=before,after=after,evaluations=fit.nfev)
