"""Bindings for combination_slam native cores. No silent algorithm fallback."""
import ctypes as ct
import os,threading
from pathlib import Path
import numpy as np
from scipy.spatial import cKDTree
from airy_slam_math import voxel,transform

ALGORITHMS=('plane_localization','context_localization')
_libraries={};_library_lock=threading.Lock()
F=np.ctypeslib.ndpointer(dtype=np.float32,flags='C_CONTIGUOUS')
I=np.ctypeslib.ndpointer(dtype=np.int32,flags='C_CONTIGUOUS')

def library(algorithm):
    if algorithm not in ALGORITHMS:raise ValueError('未知定位算法：'+str(algorithm))
    with _library_lock:
        if algorithm in _libraries:return _libraries[algorithm]
        directory=Path(os.environ.get('AIRY_NATIVE_DIR',str(Path(__file__).parent)))
        path=directory/('libairy_'+algorithm+'.so')
        if 'AIRY_NATIVE_DIR' not in os.environ and not path.is_file():
            # colcon --symlink-install imports Python modules from src/scripts,
            # while native targets live in the package's installed libexec dir.
            from ament_index_python.packages import get_package_prefix
            path=Path(get_package_prefix('starmap_3d_mapping'))/'lib/starmap_3d_mapping'/path.name
        lib=ct.CDLL(str(path));lib.af_error.restype=ct.c_char_p
        lib.af_create.argtypes=[ct.c_float];lib.af_create.restype=ct.c_void_p
        lib.af_destroy.argtypes=[ct.c_void_p];lib.af_destroy.restype=None
        lib.af_add.argtypes=[ct.c_void_p,F,ct.c_int,F];lib.af_add.restype=ct.c_int
        lib.af_finish.argtypes=[ct.c_void_p];lib.af_finish.restype=ct.c_int
        lib.af_candidates.argtypes=[ct.c_void_p,F,ct.c_int,F,F,ct.c_int];lib.af_candidates.restype=ct.c_int
        lib.af_track.argtypes=[ct.c_void_p,F,ct.c_int,F,F,F];lib.af_track.restype=ct.c_int
        if algorithm=='plane_localization':lib.af_segment.argtypes=[F,ct.c_int,I,F,ct.c_int];lib.af_segment.restype=ct.c_int
        _libraries[algorithm]=lib;return lib

def checked(lib,result):
    if result is None or result==0 and not isinstance(result,int) or isinstance(result,int) and result<0:
        raise RuntimeError((lib.af_error() or b'Native localization error').decode(errors='replace'))
    return result

def points_buffer(points,limit=150000):
    p=np.asarray(points,dtype=np.float32)
    if p.ndim!=2 or p.shape[1]!=3 or len(p)>limit or not np.isfinite(p).all():raise ValueError('点云尺寸或数值无效')
    return np.ascontiguousarray(p)

class NativeIndex:
    def __init__(self,algorithm,frames,poses):
        self.handle=None;self.algorithm=algorithm;self.lib=library(algorithm)
        if not frames or len(frames)!=len(poses):raise ValueError('关键帧地图无效')
        # Bound native input memory without truncating the spatial extent of the map.
        budget=min(6000,max(1000,1500000//len(frames)))
        clouds=[voxel(f['points'],.18,budget) for f in frames]
        global_clouds=[transform(p,t) for p,t in zip(clouds,poses)]
        extent=max(4.,max(float(np.max(np.abs(p)))+2 for p in global_clouds if len(p)),max(float(np.max(np.abs(p)))+2 for p in clouds if len(p)))
        self.target=voxel(np.concatenate(global_clouds),.12,500000);self.nearest=cKDTree(self.target)
        self.handle=checked(self.lib,self.lib.af_create(extent))
        try:
            for p,t in zip(clouds,poses):
                a=points_buffer(p);t=np.ascontiguousarray(t,dtype=np.float32)
                checked(self.lib,self.lib.af_add(self.handle,a,len(a),t))
            checked(self.lib,self.lib.af_finish(self.handle))
        except BaseException:self.close();raise
    def close(self):
        if self.handle:self.lib.af_destroy(self.handle);self.handle=None
    def __del__(self):self.close()
    def candidates(self,points):
        a=points_buffer(points);poses=np.zeros((12,4,4),np.float32);scores=np.zeros(12,np.float32)
        n=checked(self.lib,self.lib.af_candidates(self.handle,a,len(a),poses,scores,12))
        return [(p.astype(float),float(s)) for p,s in zip(poses[:n],scores[:n]) if s>=.12]
    def track(self,points,seed):
        if not self.handle:raise RuntimeError('定位索引已关闭')
        a=points_buffer(points);t=np.ascontiguousarray(seed,dtype=np.float32)
        if t.shape!=(4,4) or not np.isfinite(t).all():raise ValueError('初始位姿无效')
        out=np.eye(4,dtype=np.float32);metrics=np.zeros(4,np.float32)
        ok=checked(self.lib,self.lib.af_track(self.handle,a,len(a),t,out,metrics))==1
        q=dict(ok=False,ndt_constraints=int(metrics[0]),ndt_cost=float(metrics[1]),iterations=int(metrics[2]),overlap=0.,rmse=0.)
        if not ok:return out.astype(float),q
        distances,_=self.nearest.query(transform(voxel(points,.22,6000),out),workers=1)
        inliers=distances<.3;overlap=float(np.mean(inliers));rmse=float(np.sqrt(np.mean(distances[inliers]**2))) if inliers.any() else 1.
        q.update(ok=overlap>=.55 and rmse<=.18,overlap=overlap,rmse=rmse)
        return out.astype(float),q

def segment_planes(xyz):
    a=points_buffer(xyz);labels=np.full(len(a),-1,np.int32);geometry=np.zeros((2048,7),np.float32);lib=library('plane_localization')
    n=checked(lib,lib.af_segment(a,len(a),labels,geometry,len(geometry)))
    return labels,geometry[:n].copy()

class PlaneColors:
    """Session-stable IDs matched by normal, offset and overlapping patch bounds."""
    def __init__(self):self.previous=[];self.next_id=0
    def assign(self,xyz,labels,geometry):
        result=np.full(len(labels),-1,np.int32);current=[];used=set()
        for i,g in enumerate(geometry):
            mask=labels==i
            if not mask.any():continue
            p=xyz[mask];lo,hi=p.min(0),p.max(0);n=g[3:6].astype(float);n/=max(np.linalg.norm(n),1e-9);center=g[:3]
            choices=[]
            for old in self.previous:
                ident,on,oc,ol,oh=old
                if ident in used:continue
                if abs(float(n@on))<.985 or abs(float(n@(center-oc)))>.20:continue
                if np.any(lo>oh+.6) or np.any(hi<ol-.6):continue
                choices.append((np.linalg.norm(center-oc),ident))
            if choices:ident=min(choices)[1]
            else:ident=self.next_id;self.next_id+=1
            used.add(ident);current.append((ident,n,center.copy(),lo,hi));result[mask]=ident
        self.previous=current;return result
