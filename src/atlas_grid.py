"""Cloud Atlas 2D. One fixed-resolution accumulator for live and archived scans."""
from pathlib import Path
import os,sys,time,ctypes as C,struct,hashlib,json,re,math,socket,zlib,shutil,tempfile,traceback
import numpy as np
from ctypes import c_float as F,c_int as I,c_void_p as P
lib=C.CDLL(str(Path(__file__).with_name('libatlas_grid.so')))
cast=lib.integrate
cast.argtypes=[P,P,P,I,I,F,F,F,P,I,F,F,F,C.c_uint32,F,F,F]
cast.restype=I
UNKNOWN=205
def require(ok,why):
    if not ok:raise ValueError(why)
def height(points,pos):
    rel=points-pos
    z=rel[:,2];r2=rel[:,0]**2+rel[:,1]**2
    v=z[(z<-.05)&(z>-.38)&(r2<3.)&(r2>.09)]
    if len(v)<25:return None
    peak=np.histogram(v,range=(-.38,-.04),bins=34)[0].argmax()*.01-.375
    a=v[np.abs(v-peak)<.035]
    return -float(np.median(a)) if len(a)>=max(20,.18*len(v)) else None

class Grid:
    def __init__(self,origin,shape,res):
        self.origin=np.array(origin,float)
        self.res=res
        h,w=map(int,shape)
        require(w>0 and h>0 and w*h<=12000000 and max(h,w)<20000,'超出单图内存预算，请分区建图')
        self.hits=np.zeros((h,w),'u2')
        self.free=np.zeros_like(self.hits)
        self.seen=np.zeros((h,w),'u4')
        self.epoch=0
    def add(self,points,pos,eye,radius):
        a=np.ascontiguousarray(points,dtype='f4')
        require(a.ndim==2 and a.shape[1]==3 and len(a)<2000000 and np.isfinite(pos).all(),'点云或位姿无效')
        self.epoch+=1
        h,w=self.hits.shape
        n=cast(self.hits.ctypes.data,self.free.ctypes.data,self.seen.ctypes.data,w,h,*self.origin,self.res,
               a.ctypes.data,len(a),*pos[:2],pos[2]-eye,self.epoch,radius,.065,1.90)
        require(n>=0,'轨迹超出栅格')
    def image(self,support=None):
        occ=self.hits;free=self.free
        pixels=np.full(occ.shape,UNKNOWN,'u1')
        if support is None:
            pixels[(free>0)&(free>occ)]=254
            pixels[(occ>0)&(occ>=free*.30)]=0
        else:
            # Never label weak/disputed obstacle evidence as free without repeated traversals.
            from scipy.ndimage import maximum_filter
            near=maximum_filter(support,size=3)
            solid=(occ>=2)&near&(occ>=free*.14)
            free_mask=(free>=2)&((occ==0)|((~near)&(free>=occ*5.0)))
            pixels[free_mask&~support]=254
            pixels[solid|(support&(occ>=1))]=0
        return pixels

class Session:
    def __init__(self,root):
        from atlas_fusion import archive as arc
        self.arc=arc
        self.root=root
        self.arcfile=None
        self.clean=root/'map_clean.pcd'
        if (root/'index.json').is_file():
            self.meta=json.loads(self.regular(root/'index.json').read_text())
            self.arcfile=self.regular(root/'original.zst').open('rb')
            with self.regular(self.clean).open('rb') as f:
                require(hashlib.file_digest(f,'sha256').hexdigest()==self.meta['map_sha256'],'静态地图校验失败')
        else:
            self.raw=root/'original' if (root/'original/session').is_dir() else root
            if not self.clean.is_file():self.clean=self.raw/'map_clean.pcd'
        self.regular(self.clean)
    def regular(self,p):
        require(p.resolve()==p and p.is_file() and p.stat().st_size>0,'文件缺失或路径异常 '+p.name)
        return p
    def read(self,src):
        name='session/'+src
        if self.arcfile is None:
            p=self.regular(self.raw/name)
            require(p.stat().st_size<=64*1024**2,'关键帧过大')
            return p.read_bytes()
        arc=self.arc
        pos,n,size,stride,digest=self.meta['files'][name]
        require(0<size<=64*1024**2 and 0<n<=arc.bound(size) and stride in (0,16) and pos>=0,'索引无效')
        self.arcfile.seek(pos);data=self.arcfile.read(n)
        buf=C.create_string_buffer(size)
        require(len(data)==n and arc.decompress(buf,size,data,n)==size,'帧解压失败')
        raw=arc.xform(buf.raw,stride,True)
        require(arc.sha(raw)==digest,'关键帧校验失败')
        return raw
    def poses(self):
        import yaml
        meta=yaml.safe_load(self.read('session.yaml'))
        require(meta.get('scan_frame')=='sensor' and meta.get('pose_convention')=='parent_from_sensor'
                and meta.get('scan_kind')=='single','不支持的关键帧坐标系')
        import io
        a=np.loadtxt(io.BytesIO(self.read('optimized_poses.txt')),ndmin=2).reshape(-1,3,4)
        require(2<=len(a)==int(meta['keyframes']) and np.isfinite(a).all(),'轨迹不完整')
        r=a[:,:,:3]
        require(np.max(np.abs(r@r.transpose(0,2,1)-np.eye(3)))<.002 and np.all(np.linalg.det(r)>.998)
                and np.abs(a[:,:,3]).max()<10000,'轨迹旋转或范围异常')
        return a.astype('f4')
    def points(self,i,t):
        data=self.read('Scans/%06d.pcd'%i)
        xyz=pcd(data)
        return xyz@t[:,:3].T+t[:,3]

def pcd(data):
    head=data[:2048].split(b'DATA binary\n')[0]
    require(len(head)<2048 and b'FIELDS x y z intensity' in head and b'TYPE F F F F' in head,'需要 XYZI 二进制点云')
    n=int(re.search(rb'POINTS\s+(\d+)',head)[1])
    start=len(head)+12
    require(n>0 and data[len(head):start]==b'DATA binary\n' and len(data)==start+n*16,'点云长度异常')
    return np.frombuffer(data,'<f4',offset=start).reshape(-1,4)[:,:3]


import sqlite3
from functools import lru_cache
RES=.10
METHOD='survey10_evidence_v4'
# One byte per cell. The low nibble records independent beam histories,
# Codes >=16 mark confirmed cells, 64 preserves the underlying history.
# 0 unseen, 1 clear, 2/3 provisional, 4..6 and 13 provisional in known clear
# space, 7 disputed, 8..12 persistent. No hits are votes for free space.
CONFIRMED=16
HIT_STATE=np.array([2,4,3,9,5,6,13,9,10,11,12,12,12,9],'u1')
CLEAR_STATE=np.array([1,1,1,1,1,1,1,1,7,8,9,10,11,1],'u1')

_trace=C.CDLL(str(Path(__file__).with_name('libatlas_beam.so'))).atlas_beam
_trace.argtypes=[P,I,F,F,F,F,F,F,P,P]
_trace.restype=I

def trace_beams(full,p,eye,origin,geometry=None):
    if geometry is None:geometry=np.zeros((305,305),'u4')
    require(geometry.shape==(305,305) and geometry.dtype==np.uint32 and geometry.flags.c_contiguous and geometry.flags.writeable,'障碍几何页异常')
    rays=np.ascontiguousarray(full,dtype='f4')
    require(rays.ndim==2 and rays.shape[1]==3,'完整点云格式错误')
    data=np.zeros((305,305),'u1')
    if len(rays):
        code=_trace(rays.ctypes.data,len(rays),*p,eye,*origin,data.ctypes.data,geometry.ctypes.data)
        require(code==0,'光线高度核查失败')
    return data

def strata(z):
    # Separate low steps/feet from mid-height returns and overhangs.
    levels=np.searchsorted(np.array([.15,.27,.45,.70,1.,1.35,1.65],'f4'),z)
    return np.left_shift(1,levels).astype('u1')

def structure(bits):
    # 8-connected physical support accelerates confirmation. A pole or
    # chair leg can supply its own support in another height band.
    present=bits!=0
    other=np.zeros_like(present)
    other[1:]|=present[:-1];other[:-1]|=present[1:]
    v=present|other
    other[:,1:]|=v[:,:-1];other[:,:-1]|=v[:,1:]
    vertical=(bits&(bits-1))!=0
    # Adjacent height bands can be the same thin sheet straddling a
    # bin boundary. Require a gap of at least one band to overrule a
    # contradictory sight line. A low, stable return is still retained.
    lowest=bits & ((~bits)+np.uint8(1))
    tall=(bits.astype('u2') >= (lowest.astype('u2')<<2)) & vertical
    return present.astype('u1') + (present & (other|vertical)) + tall

def project_static(cloud,left,bottom,shape,ground):
    """Project actual 3-D columns only. Never bridge gaps with neighbours."""
    h,w=shape
    out=np.zeros((h,w),'u1')
    if not len(cloud):return out
    x,y,z=cloud.T
    z=z-ground
    ok=(z>=.065)&(z<=1.9)&np.isfinite(x)&np.isfinite(y)
    x=np.floor(x[ok]*10).astype(np.int32)-left
    y=np.floor(y[ok]*10).astype(np.int32)-bottom
    keep=(x>=0)&(x<w)&(y>=0)&(y<h)
    idx=y[keep]*w+x[keep]
    np.bitwise_or.at(out.ravel(),idx,strata(z[ok][keep]))
    return structure(out)

_surface=C.CDLL(str(Path(__file__).with_name('libatlas_beam.so'))).atlas_surface
_surface.argtypes=[P,I,I,I,P,P]
_surface.restype=I
def local_surface(cloud,left,bottom,level):
    pts=np.ascontiguousarray(cloud,dtype='f4')
    require(pts.ndim==2 and pts.shape[1]==3 and level.shape==(305,305)
            and level.dtype==np.float32 and level.flags.c_contiguous,'局部曲面异常')
    out=np.zeros(level.shape,'u1')
    if len(pts):
        require(_surface(pts.ctypes.data,len(pts),left,bottom,level.ctypes.data,
                        out.ctypes.data)==0,'局部曲面投影失败')
    return structure(out)

def update_evidence(history,base,proof,seen,target,free,strength,retire):
    """Update raw time evidence once per scan, independently of 3-D sampling.

    Bits 0..2 count consecutive low endpoints skipped by stride sampling.
    Bits 3..4 store the best confirmed persistence tier since the last
    verified traversal. Bit 5 records corroboration by a static surface.
    Bit 6 extends the crossing counter from level -3. Never derive this
    tier from a displayed pixel.
    """
    low=target&free
    run=history&7
    run[(seen&~low)|(retire)]=0
    run[low]=np.minimum(run[low]+1,6)
    stable=(base>=8)&(base<=12)
    # Tier 1 requires a multi-height column; 2 requires a supported
    # structure; 3 allows an isolated return with its own persistent hits.
    tier=(history>>3)&3
    tier=np.maximum(tier,((proof>=80)&(base!=4)&(base!=2)&((proof&7)<4)).astype('u1'))
    backed=stable|(strength>=8)
    tier[backed]=np.maximum(tier[backed],2)
    tier[(stable&(base>=11))|(run>=6)]=3
    tier[retire]=0
    history[:]=run|(tier<<3)|(history&32)
    history[retire]=0

def combine_support(physical,static,history):
    # Static existence is mandatory. Repeated scans provide the vertical
    # shape even when only one 3-D return survives surface thinning.
    tier=(history>>3)&3
    return np.where((tier==0)|(static==0),static,
        np.maximum(physical,np.minimum(static,2))).astype('u1')

def classify(base,support,proof,enclosed,history):
    """The sole projection rule for current, cached and re-optimized surveys."""
    tier=(history>>3)&3
    sparse=(base==1)&((history&7)>0)&(support!=0)
    solid=(tier!=0)&(support!=0)&(support+tier>=4)
    # A missing cell is fillable only if actual beams crossed it on >=4
    # scans, including a low beam, and nearby free samples corroborate it.
    # This flag does not feed evidence back into later updates.
    passable=(base==0)&enclosed&(support==0)&((proof&15)>=12)&(proof<16)
    # A visible multi-height column contradicts a free ray. Hold it
    # as unknown pending confirmation, retaining the underlying history.
    base=np.where((((support==3)&(base==1)&((proof&15)!=15))|sparse)&~solid,15,base)
    occupancy=base | (solid.astype('u1')*CONFIRMED)
    return np.where(passable,14,occupancy).astype('u1')

def neighbours(raw):
    # Neighbour votes use underlying observations, never display flags.
    # State 15 encodes a previously traversed but disputed column.
    b=((raw&15)==1)|((raw&15)==15)
    total=np.zeros((b.shape[0]-2,b.shape[1]-2),'u1')
    for i in range(3):
        for j in range(3):
            if i!=1 or j!=1:total+=b[i:i+total.shape[0],j:j+total.shape[1]]
    return total>=5

def guard_parallel(direct,history,x0,y0):
    """A beam down the length of a thin wall is not a through-wall observation."""
    # Use the previous scan's immutable 5-cell halo across tile seams.
    # Only examine candidates which actually have a central low ray.
    y,x=np.nonzero(direct & ((history[5:-5,5:-5]&31)>=7))
    if not x.size:return
    u=x+.5-x0;v=y+.5-y0
    r=np.maximum(np.abs(u),np.abs(v))
    u/=r;v/=r
    nx=np.rint(-v).astype(int);ny=np.rint(u).astype(int)
    x+=5;y+=5
    def strong(x,y):return (history[y,x]&31)>=4
    along=~(strong(x+2*nx,y+2*ny)&strong(x-2*nx,y-2*ny))
    for k in (-4,-2,2,4):
        i=x+np.rint(u*k).astype(int);j=y+np.rint(v*k).astype(int)
        along&=strong(i,j)|strong(i+nx,j+ny)|strong(i-nx,j-ny)
    direct[y[along]-5,x[along]-5]=False

def project_file(s,session,path,eye):
    """Join clean XYZI to the same evidence tiles without a full-area buffer."""
    from scipy.spatial import cKDTree
    file=session.clean
    with file.open('rb') as f:head=f.read(2048).split(b'DATA binary\n')[0]
    require(len(head)<2048 and b'FIELDS x y z intensity' in head and b'TYPE F F F F' in head,'无效静态点云')
    n=int(re.search(rb'POINTS\s+(\d+)',head)[1])
    start=len(head)+12
    require(n>0 and file.stat().st_size==start+16*n,'静态地图长度错误')
    cells={tuple(k) for k in s.db.execute('select x,y from cells where l=0')}
    require(bool(cells),'未获得可复核的区域')
    # Temporary binary support is page-backed. Never bake an older projection
    # into a live cache, even if a second export uses that cache again.
    support=Survey(pyramid=False)
    try:
        tree=cKDTree(path[:,:2])
        for i in range(0,n,200000):
            block=np.memmap(file,dtype='<f4',mode='r',offset=start+16*i,shape=(min(200000,n-i),4))
            pts=block[:,:3].copy();del block
            pts=pts[np.isfinite(pts).all(axis=1)&(np.abs(pts)<20000).all(axis=1)]
            if not len(pts):continue
            # Query the floor reference once per metre, including ramps.
            metre=np.floor(pts[:,:2]).astype('i4')
            key=metre[:,0].astype('i8')*50000+metre[:,1]+25000
            uniq,inv=np.unique(key,return_inverse=True)
            ref=np.column_stack((uniq//50000,uniq%50000-25000))+.5
            ground=path[tree.query(ref)[1],2][inv]-eye
            z=pts[:,2]-ground
            good=(z>=.065)&(z<=1.9)
            bands=strata(z[good]);pts=pts[good]
            if not len(pts):continue
            x,y=np.floor(pts[:,:2]*10).astype('i4').T
            keys=(x//SIDE)*8192+y//SIDE+4096
            order=np.argsort(keys,kind='stable')
            keys=keys[order]
            cut=np.r_[0,np.flatnonzero(np.diff(keys))+1,len(order)]
            with support.db:
                for a,b in zip(cut[:-1],cut[1:]):
                    k=int(keys[a]);u,v=k//8192,k%8192-4096
                    if (u,v) not in cells:continue
                    idx=order[a:b]
                    tile=support.lookup(0,u,v)
                    np.bitwise_or.at(tile,(y[idx]%SIDE,x[idx]%SIDE),bands[idx])
                    support._save((0,u,v),tile)
        total=0;count=0;filled=0;reinforced=0
        with s.db:
            for u,v in cells:
                tile=s.lookup(0,u,v)
                x,y=u*SIDE,v*SIDE
                projected=support.read((x-1,y-1,x+SIDE+1,y+SIDE+1))
                # The static cloud can reject a transient, but the shape of a
                # candidate comes only from direct scan observations.
                columns=s.read((x-1,y-1,x+SIDE+1,y+SIDE+1),-4)
                mask=structure((columns>>24).astype('u1'))[1:-1,1:-1]
                mask=combine_support(mask,structure(projected)[1:-1,1:-1],s.lookup(-2,u,v))
                base=tile&15
                base[base==14]=0
                base[base==15]=1
                context=s.read((x-1,y-1,x+SIDE+1,y+SIDE+1))
                context[projected!=0]=0
                around=neighbours(context)
                tile[:]=classify(base,mask,s.lookup(-1,u,v),around,s.lookup(-2,u,v))
                filled+=int((tile==14).sum())
                stable=(base>=8)&(base<=12)
                total+=int((stable&(tile<CONFIRMED)).sum())
                count+=int((tile>=CONFIRMED).sum())
                reinforced+=int((~stable&(tile>=CONFIRMED)).sum())
                s._save((0,u,v),tile)
        return dict(source_points=n,matched=count,unmatched=total,beam_fill=filled,vertical=reinforced)
    finally:support.close()
SIDE=128
ZONE=16*SIDE
MAX_AREA=16000000
MAX_AXIS=16000
def sample_scan(a):
    return a[::max(1,(len(a)+5999)//6000)]

def blocks(x0,y0,x1,y1):
    for j in range(y0//SIDE,(y1-1)//SIDE+1):
        for i in range(x0//SIDE,(x1-1)//SIDE+1):
            x,y=i*SIDE,j*SIDE
            a,b=max(x,x0),max(y,y0)
            c,d=min(x+SIDE,x1),min(y+SIDE,y1)
            yield (i,j),np.s_[b-y:d-y,a-x:c-x],np.s_[b-y0:d-y0,a-x0:c-x0]

def floor_pixels(raw,observed=None,step=1,layers=False):
    """Visual footprint only. Never use for trajectory tests, planning or votes.

    Every observed column remains visible while hits are provisional.
    Flood the exterior on the overview itself. A one-cell closing seals
    narrow cracks at 10 cm only. No convex hull across rooms or submaps.
    Reserve 253 on the UI wire to recover the exact unknown mask on demand.
    """
    from scipy.ndimage import label,maximum_filter,minimum_filter
    footprint=(raw!=UNKNOWN) if observed is None else observed
    if not footprint.any() or footprint.all():
        interior=footprint
    else:
        rim=np.pad(footprint,2,constant_values=False)
        if step==1:maximum_filter(rim,size=3,output=rim)
        groups,_=label(~rim)
        rim[:]=groups!=groups[0,0]
        del groups
        if step==1:minimum_filter(rim,size=3,output=rim)
        interior=rim[2:-2,2:-2]
    view=raw.copy()
    view[interior & (raw==UNKNOWN)]=253 if layers else 254
    return view

def save_floor(stage,quality,states,raw,step):
    # A one-bit difference mask for the desktop. Never published to Nav2.
    picture=floor_pixels(raw,states!=0,step,True)
    quality['floor_mask_sha256']=png(stage/'floor.png',picture==253)

class Survey:
    """One 10 cm evidence grid, shared by live updates, final rendering and history.
    Only touched pages occupy disk. Display levels never feed votes back to level 0.
    """
    def __init__(self,cache=None,pyramid=True):
        self.db=sqlite3.connect(str(cache) if cache else '',timeout=3)
        if cache:self.db.execute('pragma journal_mode=wal')
        self.db.execute('pragma cache_size=-4096')
        self.db.execute('pragma temp_store=file')
        self.db.execute('pragma synchronous=normal')
        self.db.execute('create table if not exists cells(l integer,x integer,y integer,v blob,primary key(l,x,y)) without rowid')
        self.db.execute('create table if not exists stats(id integer primary key,v text)')
        self.db.execute('create table if not exists pauses(a integer,b integer)')
        self.pyramid=pyramid
        self.lookup=lru_cache(maxsize=160)(self._load)
        self.bounds=None;self.mount=.17;self.samples=0;self.eye=.17;self.frames=0;self.last_pos=None
        self.first_ts=self.last_ts=0;self.max_gap=0
        row=self.db.execute('select v from stats where id=1').fetchone()
        if row:
            s=json.loads(row[0])
            if s.get('method')!=METHOD or s.get('wall_history')!=3:
                self.db.close()
                raise ValueError('栅格缓存版本已变化，需要从关键帧重算')
            self.mount=s['mount'];self.samples=s['samples'];self.bounds=s['bounds'];self.eye=s['eye'];self.frames=s['frames'];self.last_pos=s['pos']
            self.first_ts,self.last_ts,self.max_gap=s['times']
        self.table=np.full(256,UNKNOWN,'u1')
        self.table[CONFIRMED:]=0;self.table[14]=254
        self.table[0]=UNKNOWN;self.table[1]=254
    def close(self):
        self.lookup.cache_clear()
        self.db.close()
    def _load(self,l,i,j):
        row=self.db.execute('select v from cells where l=? and x=? and y=?',(l,i,j)).fetchone()
        dtype='u4' if l==-4 else ('f4' if l in (-5,-6) else 'u1')
        if row is None:return np.zeros((SIDE,SIDE),dtype)
        raw=zlib.decompress(row[0])
        return np.frombuffer(raw,dtype).reshape(SIDE,SIDE).copy()
    def _save(self,key,tile):
        self.db.execute('insert or replace into cells values(?,?,?,?)',(*key,zlib.compress(tile,1)))
    def read(self,bounds,level=0):
        x0,y0,x1,y1=bounds
        require(0<x1-x0<=MAX_AXIS and 0<y1-y0<=MAX_AXIS and (x1-x0)*(y1-y0)<=MAX_AREA,'超出单区预算')
        a=np.zeros((y1-y0,x1-x0),'u4' if level==-4 else 'u1')
        for (i,j),dst,src in blocks(*bounds):
            a[src]=self.lookup(level,i,j)[dst]
        return a
    def overview(self,box,limit=410,render=False):
        x0,y0,x1,y1=box
        step=1
        while max(x1-x0,y1-y0)>limit*step:step*=2
        left,bottom=x0//step,y0//step
        right,top=-(-x1//step),-(-y1//step)
        level=(step.bit_length()-1)//2
        f=step//(4**level)
        a=self.read((left*f,bottom*f,right*f,top*f),level)
        if f==2:
            a=np.maximum(a[::2],a[1::2]);a=np.maximum(a[:,::2],a[:,1::2])
        # The max pyramid preserves both predicates: any observed (>0)
        # and any confirmed (>=16), including thin obstacles at every scale.
        raw=self.table[a[::-1]]
        if render:raw=floor_pixels(raw,a[::-1]!=0,step,render=='layers')
        return raw,left*step,top*step,step
    def padded(self):
        require(self.bounds is not None,'未观测到有效栅格')
        a,b,c,d=self.bounds
        return (a-6,b-6,c+6,d+6)
    def local_floor(self,x,y,p):
        """Bounded nearest-pose terrain index. The archive uses the same
        metre-centred metric via its complete pose tree. Distance zero
        means no reference. Keep distances and z in separate float pages.
        """
        a=x//10;b=y//10;c=(x+304)//10+1;d=(y+304)//10+1
        u,v=np.ogrid[b:d,a:c]
        dist=((u+.5-p[1])**2+(v+.5-p[0])**2+1).astype('f4')
        ref=np.empty_like(dist)
        for (i,j),dst,src in blocks(a,b,c,d):
            page=self.lookup(-5,i,j);height=self.lookup(-6,i,j)
            old=page[dst]
            closer=(old==0)|(dist[src]<old)
            if closer.any():
                old[closer]=dist[src][closer]
                height[dst][closer]=p[2]
                self._save((-5,i,j),page);self._save((-6,i,j),height)
            ref[src]=height[dst]
        # Use a running mount estimate, not the last bump in the floor.
        ref-=self.mount
        return ref[((np.arange(y,y+305)//10)-b)[:,None],((np.arange(x,x+305)//10)-a)[None,:]]
    def integrate(self,pts,p,stamp=0,surface=None):
        require(np.isfinite(p).all() and np.max(np.abs(p))<10000,'位姿无效')
        full=pts
        pts=sample_scan(pts)
        est=height(pts,p)
        if est is not None and .07<est<.35:
            self.eye=.7*self.eye+.3*est
            self.samples+=1
            self.mount+=(est-self.mount)/self.samples
        i,j=map(int,np.floor(p[:2].astype(float)*10))
        d=152
        tile=Grid(np.array([i-d,j-d])*RES,(2*d+1,2*d+1),RES)
        tile.add(pts,p,self.eye,15.)
        hit=tile.hits!=0
        clear=(tile.free!=0)&~hit
        seen=hit|clear
        extent=(i-d-1,j-d-1,i+d+2,j+d+2)
        columns=self.read(extent,-4)
        geometry=columns[1:-1,1:-1].copy()
        rays=trace_beams(full,p,self.eye,tile.origin,geometry)
        columns[1:-1,1:-1]=geometry
        ends=(rays&80)!=0
        # A narrow return between the 6k samples can veto a false clear.
        dense=(rays&16)!=0
        direct=((rays&32)!=0)&~ends&~hit
        if self.frames>=7 and direct.any():
            guard_parallel(direct,self.read((i-d-5,j-d-5,i+d+6,j+d+6),-3),
                           p[0]*10-i+d,p[1]*10-j+d)
        rays&=9
        rays[dense|hit]=0
        # Full-resolution near-field endpoints are independent corroboration,
        # never raw occupancy. Keep the original first-hit geometry intact.
        trace=seen|(rays!=0)|ends|direct
        around=None
        if surface is not None:
            prev=self.read((i-d-1,j-d-1,i+d+2,j+d+2))
            prev[1:-1,1:-1][clear & (prev[1:-1,1:-1]==0)]=1
            prev[1:-1,1:-1][hit]=0
        support=None
        if surface is not None:
            with self.db:
                support=local_surface(surface,i-d,j-d,self.local_floor(i-d,j-d,p))
            physical=structure((columns>>24).astype('u1'))[1:-1,1:-1]
            trace|=(support>0)&(physical>0)
            prev[1:-1,1:-1][support!=0]=0
            around=neighbours(prev)
        xs=np.flatnonzero(seen.any(axis=0));ys=np.flatnonzero(seen.any(axis=1))
        if not len(xs):return
        lo=i-d+int(xs[0]);hi=i-d+int(xs[-1])+1
        bot=j-d+int(ys[0]);top=j-d+int(ys[-1])+1
        if self.bounds is None:self.bounds=[lo,bot,hi,top]
        a,b,c,e=self.bounds
        self.bounds=[min(a,lo),min(b,bot),max(c,hi),max(e,top)]
        self.frames+=1;self.last_pos=p.tolist()
        previous=self.last_ts
        if stamp:
            require(not previous or stamp>previous,'扫描时间倒退')
            if not self.first_ts:self.first_ts=stamp
            if self.last_ts:self.max_gap=max(self.max_gap,stamp-self.last_ts)
            self.last_ts=stamp
        with self.db:
            if previous and stamp-previous>1500000000:
                self.db.execute('insert into pauses values (?,?)',(previous,stamp))
            changed={}
            for (x,y),dst,src in blocks(i-d,j-d,i+d+1,j+d+1):
                if not trace[src].any():continue
                key=(0,x,y)
                data=self.lookup(*key);piece=data[dst]
                h=hit[src];f=clear[src]
                base=piece&15
                base[base==14]=0
                base[base==15]=1
                page=self.lookup(-1,x,y)
                proof=page[dst]
                # High nibble counts distinct hit scans, low nibble holds
                # independent beam count and whether a low beam was seen.
                r=rays[src]
                # Per-cell independent scan count for low endpoints and
                # consecutive direct low passes. High rays and grazing
                # lines carry no evidence for removing a confirmed column.
                was=piece>=CONFIRMED
                evidence=self.lookup(-3,x,y)
                value=evidence[dst]
                target=dense[src]
                crossing=direct[src]
                evidence_page=self.lookup(-2,x,y)
                history=evidence_page[dst]
                strength=value&31
                misses=(value>>5)|((history&64)>>3)
                misses[crossing]=np.minimum(misses[crossing]+1,15)
                misses[h|ends[src]]=0
                # Alternating one-frame echoes and real clear passages
                # must never accumulate into a new stable obstacle.
                dilute=crossing&(strength>0)&(strength<7)
                strength[dilute]-=1
                # More independent traversals for previously confirmed,
                # vertically resolved structures. Isolated low returns
                # vacate faster when there is matching counterevidence.
                bands=(geometry[src]>>24).astype('u1')
                limit=np.where((history&24)==0,5,np.where(bands&(bands-1),11,7))
                retire=misses>=limit
                strength[retire]=0
                strength[target]=np.minimum(strength[target]+1,31)
                value[:]=strength|(misses<<5)
                self._save((-3,x,y),evidence)
                gain=(r&1)*((proof&7)<7)
                proof[:]=(proof+gain)|(r&8)
                # Retire historical confirmations once we have a sequence
                # of direct passages. Counts never survive a clear-and-rehit.
                proof[(proof&15)==15]=15
                contact=h | (dense[src]&f)
                proof[h & (base==1) & ((proof&7)>=3)]=0
                proof[contact]=(np.minimum((proof[contact]>>4)+1,15)<<4)
                # A confirmed isolated column is encoded separately from
                # the main sampled hits. A through-ray starts normal
                # clearance hysteresis. Repeated dense returns keep it.
                base[h]=HIT_STATE[base[h]]
                base[f]=CLEAR_STATE[base[f]]
                # A verified crossing can fall between the sparse sampled
                # rays. Retire even a stale high-confidence state in that case.
                through=crossing&retire
                base[through&(base>1)]=4
                proof[through&(proof>=16)]=15
                self._save((-1,x,y),page)
                update_evidence(history,base,proof,seen[src],target,f,strength,retire)
                history[:]|=(misses&8)<<3
                if (ends[src]|through).any():
                    geom=self.lookup(-4,x,y)
                    geom[dst]=geometry[src]
                    geom[dst][through]=0
                    self._save((-4,x,y),geom)
                if support is not None:
                    # Remember positive static corroboration across partial
                    # 3-D crops. Never retain it across verified removals.
                    history[(support[src]!=0)&(geometry[src]!=0)&~through]|=32
                self._save((-2,x,y),evidence_page)
                if support is None:
                    # A replay with no static cloud still records the entire
                    # history above. A missing live crop cannot create a hit.
                    mask=seen[src]|through
                    piece[mask]=base[mask]
                else:
                    mask=seen[src]|target|through|((r!=0)&(base==0))
                    confirmed=(history&32)!=0
                    mask|=confirmed&((history&24)!=0)
                    density=np.maximum(support[src],confirmed)
                    result=classify(base,combine_support(physical[src],density,history),proof,around[src],history)
                    piece[mask]=result[mask]
                # A partial live snapshot cannot erase a previously validated
                # obstacle on its own. Never copy this UI bit to a saved map.
                keep=was&(piece<CONFIRMED)&((history&24)!=0)
                piece[keep]|=64
                self._save(key,data)
                changed[x,y]=data
            # Each 4x level fits a quadrant of its parent. Max retains thin obstacles.
            if self.pyramid:
                for l in range(1,6):
                    parents={}
                    for (x,y),data in changed.items():
                        parent=self.lookup(l,x//4,y//4)
                        u=(x%4)*32;v=(y%4)*32
                        patch=parent[v:v+32,u:u+32]
                        m=np.maximum(data[::2],data[1::2])
                        m=np.maximum(m[::2],m[1::2])
                        m=np.maximum(m[:,::2],m[:,1::2])
                        m=np.maximum(m[:,::2],m[:,1::2])
                        if not np.array_equal(m,patch):
                            patch[:]=m;parents[x//4,y//4]=parent
                    if not parents:break
                    for (x,y),data in parents.items():self._save((l,x,y),data)
                    changed=parents
            s=dict(method=METHOD,wall_history=3,bounds=self.bounds,mount=self.mount,samples=self.samples,eye=self.eye,frames=self.frames,pos=self.last_pos,
                   times=[self.first_ts,self.last_ts,self.max_gap])
            self.db.execute('insert or replace into stats values(1,?)',(json.dumps(s),))
    def accumulate(self,pts,p,stamp=0,surface=None,render=False):
        self.integrate(pts,p,stamp,surface)
        x,y=map(int,np.floor(p[:2].astype(float)*10))
        a,b,c,d=self.padded() if self.bounds else (0,0,0,0)
        box=(min(a,-45,x-7),min(b,-45,y-7),max(c,45,x+8),max(d,45,y+8))
        img,left,top,step=self.overview(box,render=render)
        return img,(float(p[0])*10-left)/step,(top-float(p[1])*10)/step,step

def preview(fd,cache=None,shared_fd=None):
    shared=None
    if shared_fd is not None:
        import mmap
        shared=mmap.mmap(shared_fd,0,access=mmap.ACCESS_READ)
        os.close(shared_fd)
    pipe=socket.socket(fileno=fd)
    survey=Survey(cache)
    while True:
        packet=pipe.recv(110000)
        if not packet:break
        started=time.perf_counter()
        seq,flags,x,y,z,dx,dy=struct.unpack_from('<II5f',packet)
        p=np.array([x,y,z],'f4')
        stamp=0
        surface=None
        if flags in (2,3,4):
            rot=np.frombuffer(packet,'<f4',count=9,offset=28).reshape(3,3)
            trans=np.frombuffer(packet,'<f4',count=3,offset=64)
            if flags>=3:stamp=struct.unpack_from('<Q',packet,76)[0]
            if flags==4:
                size,count=struct.unpack_from('<II',packet,84)
                require(count<=72000,'扫描超限')
                require(shared is not None and size<=220000,'三维快照异常')
                if size:
                    cloud=np.frombuffer(shared,'<f4',count=3*size).reshape(-1,3)
                    visible=np.frombuffer(shared,'?',offset=220000*12,count=size)
                    # The parent holds this buffer immutable until our response.
                    q=rot@p+trans
                    use=visible & (np.abs(cloud[:,0]-q[0])<=22.) & (np.abs(cloud[:,1]-q[1])<=22.)
                    surface=(cloud[use]-trans)@rot
                pts=(np.frombuffer(shared,'<f4',offset=220000*13,count=3*count).reshape(-1,3)-trans)@rot
            else:
                pts=(np.frombuffer(packet,'<f4',offset={2:76,3:84}[flags]).reshape(-1,3)-trans)@rot
        else:
            pts=np.frombuffer(packet,'<f4',offset=28).reshape(-1,3)
        img,u,v,step=survey.accumulate(pts,p,stamp,surface,render='layers')
        h,w=img.shape
        cost=(time.perf_counter()-started)*1000
        packet=struct.pack('<III5f',seq,w,h,u,v,dx,-dy,cost)+img.tobytes()
        if flags in (2,3,4):packet+=struct.pack('<I',step)
        pipe.send(packet)
    survey.close()


def can_reuse(s,session,poses):
    # Live observations use continuous odometry. A corrected graph must be replayed.
    import io
    if not s.bounds or s.frames<3 or not s.first_ts:return False
    raw=np.loadtxt(io.BytesIO(session.read('odom_poses.txt')),ndmin=2).reshape(-1,3,4)
    times=np.loadtxt(io.BytesIO(session.read('times.txt')),ndmin=1).reshape(-1)
    if len(times)!=len(poses) or raw.shape!=poses.shape or not np.all(np.diff(times)>0):return False
    if abs(times[0]-s.first_ts*1e-9)>1.2 or abs(times[-1]-s.last_ts*1e-9)>1.2:return False
    if s.max_gap>1500000000:
        # Stationary keyframes can be several seconds apart. Never accept a
        # missing intermediate keyframe or an unexplained gap in moving data.
        for a,b in s.db.execute('select a,b from pauses'):
            i=int(np.searchsorted(times,a*1e-9-.0001))
            if (i+1>=len(times) or abs(times[i]-a*1e-9)>.0001 or
                    abs(times[i+1]-b*1e-9)>.0001 or b-a>3500000000 or
                    np.linalg.norm(raw[i+1,:,3]-raw[i,:,3])>.12):
                return False
    err=np.linalg.norm(raw[:,:,3]-poses[:,:,3],axis=1)+15*np.linalg.norm(raw[:,:,:3]-poses[:,:,:3],axis=(1,2))
    return bool(np.max(err)<.005 and np.linalg.norm(np.array(s.last_pos)-poses[-1,:,3])<.45)

def clearance_fraction(a):
    """Screen disconnected regions at chassis width. Do not alter map pixels."""
    from scipy.ndimage import minimum_filter,label
    # Five observed cells across cover the 0.50 m body width at 10 cm.
    # This is a preflight screen, not a swept-footprint collision test.
    core=minimum_filter(a==254,size=5,mode='constant',cval=0)
    total=int(core.sum())
    if not total:return 0.
    labels,n=label(core)
    del core
    counts=np.zeros(n+1,'u4')
    for i in range(0,len(labels),128):
        sub=labels[i:i+128]
        idx,num=np.unique(sub,return_counts=True)
        counts[idx]+=num.astype('u4')
    return float(counts[1:].max()/total)

def assess(a,box,path):
    from scipy.ndimage import label
    x,y,r,t=box;h,w=a.shape
    occ=int((a==0).sum());free=int((a==254).sum())
    labels,n=label(a==254)
    if n:
        # Count in bounded chunks without an int64 copy of the entire map.
        count=np.zeros(n+1,np.uint32)
        for i in range(0,h,256):
            b=labels[i:i+256]
            count+=np.bincount(b.ravel(),minlength=n+1).astype(np.uint32)
        largest=int(count[1:].max())
    else:largest=0
    del labels
    idx=np.floor(path[:,:2]*10).astype(int)-[x,y]
    valid=((idx>=0)&(idx<[w,h])).all(axis=1)
    pts=idx[valid]
    onfree=float((a[pts[:,1],pts[:,0]]==254).sum()/max(1,len(idx)))
    return dict(width=w,height=h,origin=[x/10,y/10,0.],resolution=RES,
        occupied_cells=occ,free_cells=free,unknown_cells=int(a.size-free-occ),
        connected_fraction=round(largest/max(free,1),4),trajectory_free=round(onfree,4),
        catalog_eligible=bool(len(path)>=5 and valid.all() and free>=400 and occ>=35 and
              onfree>=.95 and largest>.65*free and np.linalg.norm(np.ptp(path[:,:2],axis=0))>=.5))

def write_file(path,b):
    with path.open('xb') as f:
        f.write(b);f.flush();os.fsync(f.fileno())
def png(path,a):
    from PIL import Image
    with path.open('xb') as f:
        Image.fromarray(a).save(f,format='PNG',compress_level=3)
        f.flush();os.fsync(f.fileno())
    with path.open('rb') as f:return hashlib.file_digest(f,'sha256').hexdigest()
def metadata(q,name):
    import yaml
    return yaml.safe_dump(dict(image=name+'.png',mode='trinary',resolution=RES,
                origin=q['origin'],negate=0,occupied_thresh=.65,free_thresh=.196),sort_keys=False).encode()

def save_grid(s,path,stage,quality,progress):
    x,y,r,t=s.padded()
    w,h=r-x,t-y
    require(w>0 and h>0,'地图尺寸异常')
    if w*h<=MAX_AREA and max(w,h)<=MAX_AXIS:
        states=s.read((x,y,r,t))
        a=s.table[states]
        save_floor(stage,quality,states[::-1],a[::-1],1)
        del states
        quality.update(assess(a,(x,y,r,t),path))
        ratio=clearance_fraction(a)
        quality.update(clearance_width_m=.5,clearance_connected_fraction=round(ratio,4))
        if ratio<=.65:
            quality['catalog_eligible']=False
            quality['review_reason']='clearance_disconnected'
        require(quality['occupied_cells'] and quality['free_cells'],'缺少障碍物或可见空间')
        quality['sha256']=png(stage/'map.png',a[::-1])
        write_file(stage/'map.yaml',metadata(quality,'map'))
        quality.update(image='map.png',display_step=1)
    else:
        # Export bounded, overlapping metric windows, only where a base tile exists.
        # The small overview is display-only. It is never advertised as a Nav2 grid.
        zones=sorted({(i//16,j//16) for i,j in s.db.execute('select x,y from cells where l=0')})
        zone_dir=stage/'zones';zone_dir.mkdir()
        step=1
        while max(w,h)>1900*step:step*=2
        left=x//step;top=-(-t//step)
        grid=np.zeros((top-y//step,-(-r//step)-left),'u1')
        parts=[];free=occ=0
        for k,(i,j) in enumerate(zones):
            a,b=i*ZONE,j*ZONE
            core=s.read((a,b,a+ZONE,b+ZONE))
            free+=int((s.table[core]==254).sum());occ+=int((core>=CONFIRMED).sum())
            xs=np.flatnonzero(core.any(axis=0));ys=np.flatnonzero(core.any(axis=1))
            if not len(xs):continue
            u,v=a+int(xs[0]),b+int(ys[0]);c,d=a+int(xs[-1])+1,b+int(ys[-1])+1
            box=(max(x,u-50),max(y,v-50),min(r,c+50),min(t,d+50))
            # Discard empty leading and trailing rows beyond the overlap.
            m=s.read(box)
            name='zone_%05d'%k
            meta=dict(origin=[box[0]/10,box[1]/10,0.],resolution=RES,width=m.shape[1],height=m.shape[0],name=name)
            meta['sha256']=png(zone_dir/(name+'.png'),s.table[m[::-1]])
            write_file(zone_dir/(name+'.yaml'),metadata(meta,name))
            parts.append(meta)
            # Pool only the owned, nonoverlapping core into a bounded overview.
            sub=core[ys[0]:ys[-1]+1,xs[0]:xs[-1]+1]
            sl=(-(d%step))%step;sr=(-(c%step))%step
            ary=np.pad(sub,((v%step,sl),(u%step,sr)))
            if step>1:
                ary=ary.reshape(ary.shape[0]//step,step,ary.shape[1]//step,step).max((1,3))
            ox=u//step-left;oy=top-(-(-d//step))
            view=grid[oy:oy+ary.shape[0],ox:ox+ary.shape[1]]
            np.maximum(view,ary[::-1],out=view)
            progress(85+int(12*(k+1)/len(zones)))
        require(free and occ and parts,'缺少障碍物或可见空间')
        raw=s.table[grid]
        digest=png(stage/'overview.png',raw)
        save_floor(stage,quality,grid,raw,step)
        quality.update(occupied_cells=occ,free_cells=free,unknown_cells=int(w*h-free-occ),width=w,height=h,
              origin=[x/10,y/10,0.],resolution=RES,display_step=step,image='overview.png',sha256=digest,
              catalog_eligible=False,zones=parts)
    quality['free_m2']=round(quality['free_cells']*.01,3)

def build(session,stage,progress,cache=None):
    poses=session.poses()
    path=poses[:,:,3].astype(float)
    heights=[]
    for i in np.unique(np.linspace(0,len(path)-1,min(11,len(path))).astype(int)):
        value=height(session.points(i,poses[i]),path[i])
        if value is not None:heights.append(value)
    require(heights and np.std(heights)<.055,'地面高度不稳定，需分层或补扫')
    eye=float(np.median(heights))
    require(.07<eye<.35,'未确认雷达离地高度')
    require(np.ptp(path[:,2])<.65,'多楼层或大坡度，请按楼层拆分')
    progress(4)
    s=None
    if cache and Path(cache).is_file():
        try:
            s=Survey(cache,pyramid=False)
            if not can_reuse(s,session,poses):s.close();s=None
        except Exception:
            traceback.print_exc()
            if s:s.close()
            s=None
    reused=s is not None
    if not s:s=Survey(pyramid=False)
    try:
        if not reused:
            for i,t in enumerate(poses):
                s.integrate(session.points(i,t),t[:,3])
                if i%20==0:progress(5+int((i+1)*78/len(path)))
        progress(85)
        q=dict(method=METHOD,wall_history=3,input='live' if reused else 'optimized',observations=s.frames,
           keyframes=len(path),sensor_height_m=round(eye,4),height_band_m=[.065,1.9],
           frame='map',path_span_m=np.ptp(path,axis=0).round(3).tolist(),review_required=True)
        q['projection']=project_file(s,session,path,q['sensor_height_m'])
        save_grid(s,path,stage,q,progress)
        return q
    finally:
        s.close()
        if session.arcfile:session.arcfile.close()

def output_dir(root):
    old=root/'navigation'
    marker=old/'quality.json'
    if old.resolve()==old and not marker.is_symlink() and marker.is_file():
        q=json.loads(marker.read_text())
        if q.get('format')=='atlas-occupancy' and q.get('method')!=METHOD:
            return root/'navigation_10cm_v4'
    return old

def publish(folder,catalog):
    dest=output_dir(folder)
    require(dest.resolve()==dest,'导航输出路径异常')
    q=json.loads((dest/'quality.json').read_text())
    if q.get('zones'):return '大图分区保存 · %d 区 · 见 zones 目录'%len(q['zones'])
    if q.get('review_reason')=='clearance_disconnected':
        return '仅本地 · 车宽净空区不连通，请核对分区并补扫通道'
    if not q['catalog_eligible']:return '仅本地 · 请检查覆盖或补扫'
    name='atlas_'+folder.name.removeprefix('cloud_atlas_')
    if dest.name=='navigation_10cm_v4':name+='_10cm_v4'
    require(re.fullmatch(r'atlas_[a-zA-Z0-9_]+',name),'地图名称异常')
    require(catalog.resolve()==catalog and catalog.is_dir(),'导航地图库不可用')
    payload=(dest/'map.png').read_bytes()
    require(hashlib.sha256(payload).hexdigest()==q['sha256'],'栅格摘要不匹配')
    info=metadata(q,name)
    image=catalog/(name+'.png');cfg=catalog/(name+'.yaml')
    if os.path.lexists(cfg) or os.path.lexists(image) or os.path.lexists(catalog/(name+'.pgm')):
        require(cfg.resolve()==cfg and image.resolve()==image and cfg.is_file() and image.is_file()
            and cfg.read_bytes()==info and image.read_bytes()==payload,'地图库有同名文件，已保留本地结果')
        return name
    with tempfile.TemporaryDirectory(prefix='.atlas-',dir=catalog) as path:
        stage=Path(path)
        write_file(stage/'img',payload);write_file(stage/'info',info)
        os.link(stage/'img',image)
        try:os.link(stage/'info',cfg)
        except Exception:
            if image.samefile(stage/'img'):image.unlink()
            raise
    return name

def convert(src,out,catalog=None,progress=lambda x:None,cache=None):
    begin=time.monotonic()
    require(src.resolve()==src and src.is_dir() and out.resolve()==out,'地图目录异常')
    dest=output_dir(out)
    if not os.path.lexists(dest):
        out.mkdir(parents=True,exist_ok=True)
        require(shutil.disk_usage(out).free>96*1024**2,'磁盘剩余空间不足')
        with tempfile.TemporaryDirectory(prefix='.nav-',dir=out) as tmp:
            stage=Path(tmp)/'navigation';stage.mkdir()
            q=build(Session(src),stage,progress,cache)
            q.update(source=src.name,seconds=round(time.monotonic()-begin,3),format='atlas-occupancy')
            write_file(stage/'quality.json',(json.dumps(q,indent=2)+'\n').encode())
            require(not os.path.lexists(dest),'地图已有二维结果，未覆盖')
            stage.rename(dest)
    else:
        require(dest.resolve()==dest and (dest/'quality.json').is_file() and not (dest/'quality.json').is_symlink(),'同名目录已保留')
        q=json.loads((dest/'quality.json').read_text())
        require(q.get('format')=='atlas-occupancy' and q.get('method')==METHOD and q['source']==src.name and q['resolution']==RES,'已有不同的导航地图，未覆盖')
        def verify(p,sha):
            require(p.is_file() and p.resolve()==p and hashlib.sha256(p.read_bytes()).hexdigest()==sha,'已有导航图已修改，未覆盖')
        if q.get('zones'):
            verify(dest/'overview.png',q['sha256'])
            for z in q['zones']:
                require(re.fullmatch(r'zone_[0-9]+',z['name']),'分区名异常')
                p=dest/'zones'/z['name'];verify(p.with_suffix('.png'),z['sha256'])
                require(p.with_suffix('.yaml').read_bytes()==metadata(z,z['name']),'分区元数据异常')
        else:
            verify(dest/'map.png',q['sha256'])
            require((dest/'map.yaml').read_bytes()==metadata(q,'map'),'已有不同的导航地图，未覆盖')
    status='仅本地 · 请检查覆盖或补扫' if not q['catalog_eligible'] else '仅本地'
    if catalog is not None:
        try:status=publish(out,catalog)
        except Exception as exc:
            traceback.print_exc();status='仅本地 · '+str(exc)[:50]
    progress(100)
    return q,status
def export(name,cache=None):
    base=Path(os.environ['LIO_HOME'])/'maps'
    require(re.fullmatch(r'[a-zA-Z0-9_]{5,95}',name),'只能转换云图会话')
    root=base/name
    require(base.resolve()==base and root.resolve()==root,'地图目录无效')
    catalog=None
    if os.getenv('ATLAS_LIVE')=='1':
        require(base==Path('/home/ubuntu/robot_platform/data/cloud_atlas/maps'),'部署路径不符')
        catalog=base.parent.parent/'navigation/maps'
    def report(p):print('PROGRESS',p,flush=True)
    q,status=convert(root,root,catalog,report,cache)
    print('RESULT',json.dumps(dict(status=status,subdir=output_dir(root).name,free=q['free_m2'],sec=q['seconds'],catalog=status.startswith('atlas_')),ensure_ascii=False),flush=True)

if __name__=='__main__':
    os.umask(0o077);os.nice(12)
    try:
        if sys.argv[1]=='export':export(sys.argv[2],sys.argv[3] if len(sys.argv)>3 else None)
        elif sys.argv[1]=='preview':preview(int(sys.argv[2]),sys.argv[3] if len(sys.argv)>3 else None,int(sys.argv[4]) if len(sys.argv)>4 else None)
        else:raise ValueError('未知模式')
    except Exception as e:
        traceback.print_exc()
        print('FAILED',str(e)[:100],flush=True);sys.exit(2)
