"""Lossless session archive. Main display PCD is directly usable; the original is recoverable."""
import numpy as np, ctypes as c, json, shutil, os, hashlib, tempfile
from contextlib import contextmanager, nullcontext
from pathlib import Path
lib=c.CDLL('libzstd.so.1')
S=c.c_size_t;V=c.c_void_p
def func(name,args):
    f=getattr(lib,'ZSTD_'+name);f.argtypes=args;f.restype=S;return f
bound=func('compressBound',[S])
compress=func('compress',[V,S,V,S,c.c_int]);decompress=func('decompress',[V,S,V,S])
def sha(b):return hashlib.sha256(b).hexdigest()
def xform(b,stride,reverse=False):
    # Byte transpose improves lossless compression of interleaved PCL floats.
    if not stride:return b
    p=b.index(b'DATA binary\n')+12
    a=np.frombuffer(b,np.uint8,offset=p)
    return b[:p]+a.reshape((stride,-1) if reverse else (-1,stride)).T.copy().tobytes()
def syncwrite(p,b):
    with p.open('xb') as f:
        f.write(b);f.flush();os.fsync(f.fileno())

# A v1 payload contains the complete byte planes of a PCD, not independent
# transposed pieces. Preserve that order so older one-shot ZSTD readers work.
# The fast path covers the usual ~1 MiB keyframes. Only large clouds need a
# temporary on-disk transpose, at most one source file at a time.
BLOCK=4*1024**2
INLINE=2*BLOCK
MAX_FILE=8*1024**3
def digest(path):
    with path.open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()
def header_len(head,size):
    pos=head.find(b'DATA binary\n')
    return pos+12 if pos>=0 and (size-pos-12)%16==0 else 0
def pack_frame(dst,raw):
    z=c.create_string_buffer(bound(len(raw)))
    n=compress(z,len(z),raw,len(raw),1)
    if not 0<n<=len(z):raise RuntimeError('zstd error')
    dst.write(memoryview(z)[:n])

def transpose(source,dest,head,size,reverse=False):
    points=(size-head)//16
    source.seek(0)
    dest.write(source.read(head))
    for start in range(0,points,BLOCK//16):
        n=min(points-start,BLOCK//16)
        if reverse:
            a=np.empty((n,16),'u1')
            for col in range(16):
                source.seek(head+col*points+start)
                a[:,col]=np.frombuffer(source.read(n),'u1',count=n)
            dest.write(a)
        else:
            a=np.frombuffer(source.read(n*16),'u1',count=n*16).reshape(n,16)
            for col in range(16):
                dest.seek(head+col*points+start)
                dest.write(a[:,col].tobytes())

def pack_file(p,dst,blobs,scratch):
    size=p.stat().st_size
    if size>MAX_FILE:raise OverflowError('large file: retain native session')
    raw=p.read_bytes() if size<=INLINE else None
    h=sha(raw) if raw is not None else digest(p)
    if h in blobs:return blobs[h]
    pos=dst.tell()
    if raw is not None:
        stride=16 if p.suffix=='.pcd' and header_len(raw[:2048],size) else 0
        pack_frame(dst,xform(raw,stride))
    else:
        with p.open('rb') as src:
            head=header_len(src.read(2048),size) if p.suffix=='.pcd' else 0
            stride=16 if head else 0
            with tempfile.TemporaryFile(dir=scratch) if head else nullcontext(src) as planes:
                if head:transpose(src,planes,head,size)
                planes.seek(0)
                while chunk:=planes.read(BLOCK):pack_frame(dst,chunk)
    n=dst.tell()-pos
    if n>bound(size):raise RuntimeError('unexpected archive length')
    blobs[h]=[pos,n,size,stride,h]
    return blobs[h]

class Buffer(c.Structure):
    _fields_=[('addr',V),('size',S),('pos',S)]
create=func('createDStream',[]);create.restype=V
release=func('freeDStream',[V])
initialize=func('initDStream',[V])
decode=func('decompressStream',[V,c.POINTER(Buffer),c.POINTER(Buffer)])
check_error=func('isError',[S]);check_error.restype=c.c_uint

def decode_large(src,n,size,out):
    """Read legacy single frames and newer concatenated frames with bounded buffers."""
    ctx=create()
    if not ctx:raise MemoryError('zstd context')
    try:
        if check_error(initialize(ctx)):raise ValueError('zstd init failed')
        buf=c.create_string_buffer(BLOCK)
        total=0;pending=1
        while n:
            chunk=src.read(min(n,BLOCK))
            if not chunk:raise ValueError('truncated')
            n-=len(chunk)
            inp=Buffer(c.cast(c.c_char_p(chunk),V),len(chunk),0)
            while inp.pos<inp.size:
                before=inp.pos
                result=Buffer(c.addressof(buf),len(buf),0)
                pending=decode(ctx,c.byref(result),c.byref(inp))
                if check_error(pending) or (not result.pos and before==inp.pos):
                    raise ValueError('broken stream')
                total+=result.pos
                if total>size:raise ValueError('oversized stream')
                out.write(memoryview(buf)[:result.pos])
        if pending or total!=size:raise ValueError('incomplete stream')
    finally:release(ctx)

class Sink:
    def __init__(self,output):
        self.output=output
        self.sha=hashlib.sha256()
    def write(self,b):
        self.sha.update(b)
        if self.output is not None:self.output.write(b)

def unpack_file(src,n,size,stride,h,dest,compare,scratch):
    if compare and (dest.is_symlink() or digest(dest)!=h):raise ValueError('source changed')
    with nullcontext(None) if compare else new_output(dest) as tmp:
        out=Sink(tmp)
        if size<=INLINE:
            z=src.read(n)
            if len(z)!=n:raise ValueError('truncated')
            buf=c.create_string_buffer(size)
            if decompress(buf,size,z,n)!=size:raise ValueError('broken stream')
            out.write(xform(buf.raw,stride,True))
        elif not stride:
            decode_large(src,n,size,out)
        else:
            with tempfile.TemporaryFile(dir=scratch) as planes:
                decode_large(src,n,size,planes)
                planes.seek(0)
                head=header_len(planes.read(2048),size)
                if not head:raise ValueError('malformed PCD')
                transpose(planes,out,head,size,True)
        if out.sha.hexdigest()!=h:raise ValueError('hash mismatch')

@contextmanager
def new_output(dest):
    # restore() always owns a freshly created directory. Never replace a path.
    tmp=dest.open('xb')
    initial=os.fstat(tmp.fileno())
    try:
        with tmp:
            yield tmp
            tmp.flush();os.fsync(tmp.fileno())
    except BaseException:
        if dest.exists() and os.path.samestat(initial,dest.lstat()):dest.unlink()
        raise

def compact(root,start=None,wait=None):
    root=Path(root)
    stage=root/'.staged';dest=root/'archive'
    if dest.exists() or stage.exists():raise FileExistsError('reuse forbidden')
    files=sorted(root.rglob('*'))
    if start:start()
    stage.mkdir()
    index=dict(version=1,files={},links={},dirs=[])
    blobs={}
    with (stage/'original.zst').open('xb') as g:
        for p in files:
            name=p.relative_to(root).as_posix()
            if name=='refined.pcd':continue
            if p.is_symlink():
                target=os.readlink(p)
                if Path(target).is_absolute() or not p.resolve().is_relative_to(root.resolve()):raise ValueError('unexpected external link')
                index['links'][name]=target
            elif p.is_dir():index['dirs'].append(name)
            elif p.is_file():
                index['files'][name]=pack_file(p,g,blobs,stage)
        g.flush();os.fsync(g.fileno())
    if wait:wait()
    display=root/'refined.pcd'
    with display.open('rb') as src,(stage/'map_clean.pcd').open('xb') as dst:
        sink=Sink(dst)
        while chunk:=src.read(BLOCK):sink.write(chunk)
        dst.flush();os.fsync(dst.fileno())
    index['map_sha256']=sink.sha.hexdigest()
    syncwrite(stage/'index.json',json.dumps(index,sort_keys=True,separators=(',',':')).encode())
    stage.rename(dest)
    return dest

def restore(archive,out,*,compare=False):
    """Restore original files to a fresh directory only. No in-place overwrite."""
    archive=Path(archive); out=Path(out)
    index=json.loads((archive/'index.json').read_text())
    if index['version']!=1 or digest(archive/'map_clean.pcd')!=index['map_sha256']:raise ValueError('damaged archive')
    if not compare:out.mkdir(exist_ok=False)
    def target(name):
        p=out/name
        if Path(name).is_absolute() or '..' in Path(name).parts or not p.resolve().is_relative_to(out.resolve()):raise ValueError('invalid path')
        return p
    if not compare:
        for name in index['dirs']:target(name).mkdir(parents=True,exist_ok=True)
    with (archive/'original.zst').open('rb') as src:
        for name,(pos,n,sz,stride,h) in index['files'].items():
            if not (0<=sz<=MAX_FILE and 0<n<=bound(sz) and stride in (0,16)
                    and pos>=0 and pos+n<=os.fstat(src.fileno()).st_size):raise ValueError('size')
            src.seek(pos)
            unpack_file(src,n,sz,stride,h,target(name),compare,out)
    for name,dst in index['links'].items():
        p=target(name)
        if Path(dst).is_absolute() or not (p.parent/dst).resolve().is_relative_to(out.resolve()):raise ValueError('unsafe link')
        if compare:
            if os.readlink(p)!=dst:raise ValueError('changed symlink')
        else:p.symlink_to(dst)
    return len(index['files'])
def link_new(src,dst):
    """Cloud workspaces may forbid cross-directory hard links."""
    import errno
    try:os.link(src,dst);return
    except OSError as e:
        if e.errno not in (errno.EXDEV,errno.EPERM,errno.ENOTSUP):raise
    with tempfile.NamedTemporaryFile(dir=dst.parent,prefix='.copy-',delete=False) as tmp:
        p=Path(tmp.name)
        try:
            with src.open('rb') as f:shutil.copyfileobj(f,tmp,1024*1024)
            tmp.flush();os.fsync(tmp.fileno())
            def digest(path):
                with path.open('rb') as stream:return hashlib.file_digest(stream,'sha256').digest()
            if digest(src)!=digest(p):raise IOError('copy mismatch')
            os.link(p,dst)
        finally:p.unlink(missing_ok=True)

def flush(path):
    fd=os.open(path,os.O_DIRECTORY|os.O_RDONLY)
    try:os.fsync(fd)
    finally:os.close(fd)

def publish(arc,root):
    # Only retire files inventoried in this map's new private working directory.
    # Never recurse into the map collection, snapshots, or any other run.
    if root.name!='original' or root.is_symlink() or arc!=root/'archive' or arc.is_symlink():
        raise ValueError('invalid session')
    parent=root.parent
    def stamp(p):
        s=p.lstat()
        return (s.st_dev,s.st_ino,s.st_mtime_ns,s.st_size)
    info=json.loads((arc/'index.json').read_text())
    names=set(info['files'])|set(info['links'])|{'refined.pcd'}
    if not {'map.pcd','map_static.pcd','map_clean.pcd','session/optimized_poses.txt'}<=names:
        raise ValueError('incomplete session')
    originals={root/n:stamp(root/n) for n in names}
    n=restore(arc,root,compare=True)
    if digest(root/'refined.pcd')!=info['map_sha256']:raise ValueError('refined mismatch')
    outputs=['original.zst','index.json','map_clean.pcd']
    for f in outputs:link_new(arc/f,parent/f)
    flush(parent)
    if any(stamp(p)!=s for p,s in originals.items()):raise RuntimeError('session changed')
    # If interrupted during cleanup, the published complete archive wins.
    try:
        for p in originals:p.unlink()
        for d in sorted(info['dirs'],key=lambda s:len(Path(s).parts),reverse=True):
            (root/d).rmdir()
        for f in outputs:(arc/f).unlink()
        arc.rmdir();root.rmdir()
        flush(parent)
    except OSError as e:print('CLEANUP deferred',e,flush=True)
    return n

if __name__=='__main__':
    import sys
    print('已恢复文件数',restore(Path(sys.argv[1]),Path(sys.argv[2])))

