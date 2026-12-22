"""Reversible metric occupancy evidence for the real-time static 3-D layer."""
import ctypes as C
import os,time,threading
from pathlib import Path
from typing import NamedTuple
from collections import deque
import numpy as np
from atlas_grid import Grid, sample_scan, height

_lib=C.CDLL(str(Path(__file__).with_name('libatlas_change.so')))
_P=C.c_void_p
_lib.atlas_change_new.argtypes=[]
_lib.atlas_change_new.restype=_P
_lib.atlas_change_free.argtypes=[_P]
_lib.atlas_change_free.restype=None
_step=_lib.atlas_change_update
_step.argtypes=[_P,_P,C.c_int,_P,C.c_int,_P,C.c_int64,C.c_int,_P,C.c_float,C.c_float,_P]
_step.restype=C.c_int

class Evidence:
    """Single writer. State follows near-coincident map points on re-publication."""
    def __init__(self):
        self.ctx=_lib.atlas_change_new()
        if not self.ctx:raise MemoryError('3D visibility')
        self.cloud=None
    def close(self):
        if self.ctx:
            _lib.atlas_change_free(self.ctx);self.ctx=None
    def __del__(self):
        self.close()
    def update(self,cloud,scan,origin,stamp_ns):
        a,b,o=(np.ascontiguousarray(v,'f4') for v in (cloud,scan,origin))
        if (a.ndim!=2 or a.shape[1]!=3 or b.ndim!=2 or b.shape[1]!=3 or o.shape!=(3,)
            or not np.isfinite(o).all() or np.max(np.abs(o))>=10000):
            raise ValueError('Invalid observation shape or origin')
        if not self.ctx:raise RuntimeError('closed')
        keep=np.empty(len(a),bool)
        # Only the small, current 10 cm ray tile is shared. A 2-D observation
        # cannot erase a voxel by itself or infer anything about upper returns.
        lo=(np.floor(o[:2].astype(float)*10)-152)*.1
        tile=Grid(lo,(305,305),.1)
        sample=sample_scan(b)
        h=height(sample,o)
        tile.add(sample,o,h if h is not None and .10<h<.26 else .16,15.)
        cross=(tile.free>0)&(tile.hits==0)
        code=_step(self.ctx,a.ctypes.data,len(a),b.ctypes.data,len(b),o.ctypes.data,int(stamp_ns),
                   int(self.cloud is not cloud),cross.ctypes.data,*lo,keep.ctypes.data)
        if code:raise RuntimeError('3D visibility rejected data: '+str(code))
        self.cloud=cloud
        return keep

class Snapshot(NamedTuple):
    cloud:np.ndarray
    keep:np.ndarray

def shifted(base,tf):
    # Compare transforms at the sensor and at 12 m, including slow accumulated changes.
    r,t=base;R,T=tf
    return np.linalg.norm(t-T)+8.5*np.linalg.norm(r-R)>.060

class Worker:
    """A latest-only mailbox. The map, scan and origin passed to a job are immutable."""
    def __init__(self,deliver):
        self.deliver=deliver
        self.cv=threading.Condition();self.pending=None;self.stopped=False
        self.seq=None;self.last=0;self.timings=deque(maxlen=400)
        self.frames=self.drops=self.errors=self.max_removed=0
        self.thread=threading.Thread(target=self.run,name='atlas-visibility',daemon=True)
        self.thread.start()
    def offer(self,seq,cloud,points,eye,ns):
        if not len(cloud) or not len(points) or ns<=0:return
        if self.seq==seq and 0<=ns-self.last<170000000:return
        self.seq=seq;self.last=ns
        with self.cv:
            if self.stopped:return
            if self.pending is not None:self.drops+=1
            self.pending=(seq,cloud,points,eye,ns);self.cv.notify()
    def run(self):
        try:os.nice(5)
        except OSError:pass
        prev=None;engine=snap=None
        while True:
            with self.cv:
                self.cv.wait_for(lambda:self.stopped or self.pending is not None)
                if self.stopped:break
                seq,cloud,points,eye,ns=self.pending;self.pending=None
            tic=time.monotonic()
            try:
                if prev!=seq or engine is None:
                    if engine is not None:engine.close()
                    engine=Evidence();prev=seq;snap=None
                keep=engine.update(cloud,points,eye,ns)
                self.frames+=1;self.max_removed=max(self.max_removed,len(keep)-int(keep.sum()))
                if snap is None or snap.cloud is not cloud or not np.array_equal(snap.keep,keep):
                    keep.flags.writeable=False
                    snap=Snapshot(cloud,keep)
                    self.deliver(seq,snap)
            except Exception as exc:
                if self.errors<3:print('VISIBILITY fallback',repr(exc),flush=True)
                self.errors+=1;prev=None;snap=None
                self.deliver(seq,Snapshot(cloud,np.ones(len(cloud),bool)))
            self.timings.append((time.monotonic()-tic)*1000)
        if engine is not None:engine.close()
    def stats(self):
        times=list(self.timings)
        return dict(frames=self.frames,dropped=self.drops,errors=self.errors,max_hidden=self.max_removed,
                    p95_ms=round(float(np.percentile(times,95)),3) if times else 0)
    def close(self):
        with self.cv:
            self.stopped=True;self.pending=None;self.cv.notify_all()
        self.thread.join(timeout=3)
