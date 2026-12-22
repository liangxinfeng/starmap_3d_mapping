"""One low-priority evidence process. The paired-scan callback never waits on it."""
from pathlib import Path
import multiprocessing as mp
import numpy as np
import os, time, queue, json, traceback, shutil
BINS=4
MAX=120000
def mem():
    return int(next(row for row in Path('/proc/self/status').read_text().splitlines() if row.startswith('VmHWM:')).split()[1])/1024
def _worker(root,ex,buf,free,todo,status,finish):
    try:
        import ctypes,signal
        parent=mp.parent_process()
        ctypes.CDLL(None).prctl(1,signal.SIGTERM,0,0,0)
        if parent is None or not parent.is_alive():return
        os.nice(8)
        from .fusion import Builder
        builder=Builder(ex)
        views=np.frombuffer(buf,np.float32).reshape(BINS,MAX,3)
        status.send('ready')
        t0=time.process_time()
        while True:
            item=todo.get()
            if item is None:break
            idx,n,stamp,T=item
            try:builder.add(stamp,T,views[idx,:n])
            finally:free.put(idx)
            if len(builder.probes)>800000 or len(builder.layer.conflicts)>500000 or (len(builder.ts)%20==0 and mem()>900):
                raise MemoryError('worker budget reached: keep original map')
        usage=time.process_time()-t0
        status.send(dict(worker_cpu=usage,pre_mem=mem()))
        if not finish.wait(240):raise TimeoutError('finalization not requested')
        root=Path(root)
        data=builder.finish(root/'session',root/'map_clean.pcd',root/'refined.pcd')
        status.send(dict(data,work_peak=mem()))
    except Exception:
        status.send({'error':traceback.format_exc()})
    finally:status.close()

class FilterWorker:
    def __init__(self,root,config):
        import yaml
        self.root=Path(root)
        cfg=yaml.safe_load(Path(config).read_text())['/**']['ros__parameters']
        ext=np.asarray(cfg['lio.extrinsic.lidar_imu'],float)
        if ext.shape!=(12,) or not np.isfinite(ext).all():raise ValueError("bad Airy calibration")
        ctx=mp.get_context('spawn')
        self.buf=ctx.RawArray('f',BINS*MAX*3)
        self.slots=np.frombuffer(self.buf,np.float32).reshape(BINS,MAX,3)
        self.free=ctx.Queue(BINS);self.todo=ctx.Queue(BINS+1)
        self.finish=ctx.Event()
        self.fault=False
        self.recv,child=ctx.Pipe(False)
        for i in range(BINS):self.free.put(i)
        self.process=ctx.Process(target=_worker,args=(root,ext[:3],self.buf,self.free,self.todo,child,self.finish),daemon=True)
        self.copied=[];self.missed=0;self.last=0;self.sealed=False
    def read(self):
        if not self.recv.poll(60):raise TimeoutError('worker timed out')
        data=self.recv.recv()
        if isinstance(data,dict) and 'error' in data:raise RuntimeError(data['error'])
        return data
    def start(self):
        self.process.start()
        # The four shared slots can fill during warm-up. Qt does not wait on imports.
    def offer(self,stamp,T,m):
        if self.fault or self.sealed or stamp-self.last<199000000:return
        a=time.monotonic()
        n=m.width*m.height
        if not 150<=n<=MAX or m.is_bigendian or m.row_step!=m.width*m.point_step:
            self.missed+=1;return
        if [(f.offset,f.datatype) for f in m.fields if f.name in ('x','y','z')] != [(0,7),(4,7),(8,7)]:
            self.missed+=1;return
        try:i=self.free.get_nowait()
        except queue.Empty:self.missed+=1;return
        try:
            self.slots[i,:n]=np.ndarray((n,3),np.float32,m.data,strides=(m.point_step,4))
            self.todo.put_nowait((i,n,stamp*1e-9,T.copy()))
        except Exception:
            self.free.put_nowait(i);self.missed+=1;return
        self.last=stamp;self.copied.append(time.monotonic()-a)
    def seal(self):
        if not self.sealed:
            self.sealed=True;self.todo.put_nowait(None)
    def status(self):
        times=np.array(self.copied)
        return dict(input_frames=len(times),overflow=self.missed,copy_ms=(np.percentile(times,[50,95,100])*1000).tolist() if len(times) else [])
    def close(self):
        self.sealed=True
        if self.process.pid is not None:
            self.process.join(timeout=.25)
            if self.process.is_alive():
                self.process.terminate();self.process.join(timeout=1)
            if self.process.is_alive():
                self.process.kill();self.process.join(timeout=1)
        self.recv.close()
        for q in (self.free,self.todo):
            q.cancel_join_thread();q.close()
    def finalize(self,extra):
        from .archive import compact
        def ready():
            try:
                stats=self.export()
                if self.fault or self.missed*10>len(self.copied):raise RuntimeError('overloaded input')
                extra.update(stats)
            except (ValueError,RuntimeError,EOFError,TimeoutError,ConnectionError) as err:
                # Keep the original even if the supplemental process cannot finish.
                extra['fallback']=str(err)[-240:]
                if (self.root/'refined.pcd').exists():
                    raise RuntimeError('refinement rejected; retain native files') from err
                os.link(self.root/'map_clean.pcd',self.root/'refined.pcd')
        return compact(self.root,start=self.finish.set,wait=ready)
    def export(self):
        self.seal();self.finish.set()
        try:
            if self.read()!='ready':raise RuntimeError('worker did not start')
            return dict(self.read(),**self.read())
        finally:
            self.process.join(timeout=3)
            self.recv.close()





