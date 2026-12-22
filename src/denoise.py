"""352 visual denoising and separate, byte-preserving XYZI exports.

Nothing in this module publishes ROS data or changes the SLAM observations.
"""
import ctypes as c
from pathlib import Path
import os, tempfile, time, math, re, threading
from collections import deque
import numpy as np

lib=c.CDLL(str(Path(__file__).with_name('libcloud_atlas_clean.so')))
ptr=c.c_void_p; integer=c.c_int
lib.atlas_sparse.argtypes=[ptr,integer,c.c_float,ptr];lib.atlas_sparse.restype=integer
lib.atlas_support.argtypes=[ptr,integer,ptr,ptr];lib.atlas_support.restype=integer
lib.atlas_newvotes.argtypes=[ptr,integer];lib.atlas_newvotes.restype=ptr
lib.atlas_vote.argtypes=[ptr,ptr,integer,integer,ptr];lib.atlas_vote.restype=None
lib.atlas_finish.argtypes=[ptr,ptr];lib.atlas_finish.restype=None

def xyz(a):
    a=np.ascontiguousarray(a,dtype=np.float32)
    if a.ndim!=2 or a.shape[1]!=3 or len(a)>50000000:raise ValueError('无效点云')
    return a

def sparse(points,radius=.18):
    a=xyz(points)
    mask=np.zeros(len(a),np.uint8)
    code=lib.atlas_sparse(a.ctypes.data,len(a),radius,mask.ctypes.data)
    if code:raise RuntimeError('点云格式或内存异常')
    return mask

def votes(targets,records):
    """At most one vote per different scan. Never count a published map as a scan."""
    t=xyz(targets);result=np.zeros(len(t),np.uint8)
    if not len(t):return result
    if not np.isfinite(t).all() or np.max(np.abs(t))>=1e5:raise ValueError('无效候选坐标')
    obj=lib.atlas_newvotes(t.ctypes.data,len(t))
    if not obj:raise MemoryError()
    try:
        for data,pose in records:
            pts=np.ascontiguousarray(data,dtype=np.float32)
            if pts.ndim!=2 or pts.shape[1] not in (3,4) or len(pts)>50000000:raise ValueError('关键帧异常')
            matrix=None
            if pose is not None:
                m=np.ascontiguousarray(pose,dtype=np.float32)
                if m.shape!=(3,4) or not np.isfinite(m).all():raise ValueError('位姿异常')
                matrix=m.ctypes.data
            lib.atlas_vote(obj,pts.ctypes.data,len(pts),pts.shape[1],matrix)
    finally:lib.atlas_finish(obj,result.ctypes.data)
    return result

def decide(points,records,*,scan=False,known=None,collect=None,detail=None):
    """Only an isolated, non-linear return without temporal support is removed."""
    marks=sparse(points,.17 if scan else .18)
    if detail is not None:detail.append(marks!=0)
    idx=np.flatnonzero(marks==1)
    stats=dict(total=len(points),isolated=len(idx),linear=int((marks==2).sum()),confirmed=0,removed=0)
    if len(idx):
        test=points[idx]
        support=votes(test,records)
        # A live sample itself supplies the first observation.
        ok=support>=(1 if scan else 2)
        if known is not None and len(known):
            ok |= votes(test,[(known,None)])>0
        if collect is not None:collect.append(test if scan else test[ok])
        marks[idx[ok]]=0
        stats.update(confirmed=int(ok.sum()),removed=int(len(idx)-ok.sum()))
    return marks!=1,stats

def records(samples):
    return ((a,None) for a in samples)

def take(a,keep):
    if keep.all():return a
    return a[keep]

def sample(a):
    return np.ascontiguousarray(a[::max(1,math.ceil(len(a)/210000)),:3])

def display_pair(points,keep,detail):
    # A common subset makes the raw/clean toggle stable. Keep thin returns
    # and spend spare pixels on real neighbours missed by uniform sampling.
    a=xyz(points)
    if len(a)<=210000:return take(a,keep),a
    show=np.zeros(len(a),np.bool_)
    show[::math.ceil(len(a)/204000)]=True
    rare=np.flatnonzero(detail)
    show[rare[:3000]]=True
    keep=np.ascontiguousarray(keep,dtype=np.bool_)
    raw_only=show & ~keep
    show &= keep
    if lib.atlas_support(a.ctypes.data,len(a),keep.ctypes.data,show.ctypes.data):
        return sample(take(a,keep)),sample(a)
    return a[show],a[show|raw_only]

class Live:
    """Bounded evidence from independent scans in the same coordinate frame."""
    def __init__(self):
        self.frames=deque(maxlen=18)
        self.candidates=deque(maxlen=2)
        self.last=0
    def apply(self,points,stamp):
        if stamp<=self.last or stamp-self.last>600000000:
            self.frames.clear();self.candidates.clear()
        sparse_now=[]
        keep,stats=decide(points,records(tuple(self.candidates)),scan=True,collect=sparse_now)
        self.candidates.append(sparse_now[0] if sparse_now else points[:0])
        self.frames.append(points);self.last=stamp
        return take(points,keep),stats

class MapWorker:
    """Collapse obsolete map updates to one pending job, outside Qt and ROS callbacks."""
    def __init__(self,deliver):
        self.cv=threading.Condition();self.pending=None;self.closed=False
        self.deliver=deliver
        self.thread=threading.Thread(target=self.run,name='map-filter',daemon=True)
        self.thread.start()
    def submit(self,item):
        with self.cv:
            self.pending=item;self.cv.notify()
    def run(self):
        epoch=None;known=None
        while True:
            with self.cv:
                self.cv.wait_for(lambda:self.closed or self.pending is not None)
                if self.closed:return
                gen,points,frames=self.pending;self.pending=None
            if gen!=epoch:epoch=gen;known=None
            try:
                confirmed=[];detail=[]
                keep,stats=decide(points,records(frames),known=known,collect=confirmed,detail=detail)
                if stats['confirmed']:
                    # Carry only confirmed sparse map points, not every accumulated return.
                    # New map coordinates must still match within 9 cm.
                    known=confirmed[0][:20000].copy()
                else:known=None
                filtered,raw=display_pair(points,keep,detail[0])
            except Exception as e:
                print('MAP FILTER fallback',repr(e),flush=True)
                stats=None;filtered=raw=sample(points)
            self.deliver(gen,filtered,raw,stats)
    def close(self):
        with self.cv:self.closed=True;self.pending=None;self.cv.notify()
        self.thread.join(timeout=3)

def read_pcd(path):
    # Writer and keyframe files both use binary float32 XYZI, one point per row.
    with Path(path).open('rb') as f:
        head=[]
        for _ in range(60):
            line=f.readline(1024)
            if not line:break
            head.append(line)
            if line.startswith(b'DATA '):break
        meta={row.split()[0]:row.split()[1:] for row in head if row.strip()}
        for name,val in ((b'FIELDS',b'x y z intensity'),(b'SIZE',b'4 4 4 4'),
                         (b'TYPE',b'F F F F'),(b'COUNT',b'1 1 1 1'),(b'DATA',b'binary'),(b'HEIGHT',b'1')):
            if meta.get(name)!=val.split():raise ValueError('不支持的 PCD 格式 '+str(path))
        n=int(meta[b'POINTS'][0])
        if not 0<n<=50000000 or n!=int(meta[b'WIDTH'][0]) or os.fstat(f.fileno()).st_size!=f.tell()+n*16:
            raise ValueError('PCD 点数错误 '+str(path))
        data=np.fromfile(f,'<f4',count=n*4).reshape(n,4)
    return b''.join(head),data

def archived(session):
    meta=(session/'session.yaml').read_text()
    if not all(s in meta for s in ('scan_frame: sensor','pose_convention: parent_from_sensor')):
        raise ValueError('会话坐标系不匹配')
    poses=np.loadtxt(session/'optimized_poses.txt',dtype=np.float32).reshape(-1,3,4)
    n=int(re.search(r'(?m)^keyframes:\s*(\d+)',meta)[1])
    if not n or len(poses)!=n:raise ValueError('位姿数不匹配')
    for i,pose in enumerate(poses):
        _,a=read_pcd(session/'Scans'/f'{i:06d}.pcd')
        yield a,pose

def write_new(dest,head,data):
    if not len(data):raise ValueError('净化结果为空，原始地图已保留')
    header=re.sub(rb'(?m)^(POINTS|WIDTH)[ \t]+[0-9]+[ \t]*$',
                  lambda m:m[1]+b' '+str(len(data)).encode(),head)
    with tempfile.NamedTemporaryFile(dir=dest.parent,prefix='.filtered-',delete=False) as out:
        tmp=Path(out.name)
        try:
            out.write(header);data.tofile(out);out.flush();os.fsync(out.fileno())
            if tmp.stat().st_size!=len(header)+16*len(data):raise IOError('写入未完成')
            os.link(tmp,dest)  # publish the complete file, never replace an existing one
        finally:tmp.unlink(missing_ok=True)

def export(path,*,frames=None,dest=None):
    start=time.monotonic();path=Path(path)
    dest=Path(dest) if dest is not None else path.with_name(path.stem+'_clean.pcd')
    head,raw=read_pcd(path)
    source=archived(path.parent/'session') if frames is None else records(frames)
    detail=[]
    keep,info=decide(raw[:,:3],source,detail=detail)
    clean=take(raw,keep)
    filtered,original=display_pair(raw[:,:3],keep,detail[0])
    write_new(dest,head,clean)
    info.update(kept=len(clean),elapsed=round(time.monotonic()-start,3))
    print('DENOISE',dest,info,flush=True)
    return info,filtered,original

