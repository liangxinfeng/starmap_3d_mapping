"""Qt adapter. No ROS subscriptions or writes to robot control, no blocking child I/O."""
from pathlib import Path
import mmap,hashlib
import numpy as np
from collections import deque
import math,os,sys,json,socket,struct,subprocess,time,traceback,tempfile
from PyQt5.QtCore import Qt,QTimer,QProcess,QProcessEnvironment,QIODevice,QPointF,QRectF
from PyQt5.QtGui import QPainter,QImage,QColor,QPolygonF,QPen
from PyQt5.QtWidgets import QWidget,QHBoxLayout,QPushButton,QFileDialog,QButtonGroup
from view import font
from runtime import LIB,ROOT,LOGDIR

COLORS=[QColor('#0a1824').rgb()]*256
COLORS[0]=QColor('#76f5ce').rgb()
COLORS[254]=QColor('#264558').rgb()
NAV_COLORS=COLORS.copy()
COLORS[253]=COLORS[254]  # visual floor over an unknown navigation cell

def _pool_walls(raw,width,height,box):
    """Project each occupied cell centre to exactly one display pixel.

    Only reduce the visible crop. Sample the other colours at the pixel
    centre so changing the palette still reveals the original unknowns.
    """
    def axis(src,dst,lo,hi):
        i=np.arange(lo,hi+1,dtype=np.intp)
        centre=((2*i[:-1]+1)*src)//(2*dst)
        # First source centre in each destination bin, plus the end sentinel.
        edges=(2*i*src+dst-1)//(2*dst)
        bins=((2*np.arange(edges[0],edges[-1])+1)*dst)//(2*src)-lo
        return centre,edges,bins
    left,top,right,bottom=box
    x,xe,xb=axis(raw.shape[1],width,left,right)
    y,ye,yb=axis(raw.shape[0],height,top,bottom)
    out=raw[y[:,None],x]
    # Bound temporary index arrays even for a 16-million-cell archive.
    # Sparse walls are cheaper to scatter. Dense blocks use separable OR.
    rows=max(1,(262144*len(y))//((ye[-1]-ye[0])*(xe[-1]-xe[0])))
    for start in range(0,len(y),rows):
        stop=min(start+rows,len(y))
        occupied=raw[ye[start]:ye[stop],xe[0]:xe[-1]]==0
        count=np.count_nonzero(occupied)
        if not count:continue
        if count*10>occupied.size:
            cols=np.maximum.reduceat(occupied,xe[:-1]-xe[0],axis=1)
            mask=np.maximum.reduceat(cols,ye[start:stop]-ye[start],axis=0)
            out[start:stop][mask]=0
        else:
            row,col=np.divmod(np.flatnonzero(occupied),occupied.shape[1])
            out[yb[row+ye[start]-ye[0]],xb[col]]=0
    return out

def gray_pixels(image):
    gray=image.convertToFormat(QImage.Format_Grayscale8)
    raw=gray.constBits().asstring(gray.sizeInBytes())
    return np.frombuffer(raw,'u1').reshape(gray.height(),gray.bytesPerLine())[:,:gray.width()]

def read_floor(folder,meta,image):
    raw=gray_pixels(image)
    side=folder/'floor.png'
    if (meta.get('floor_mask_sha256') and side.is_file() and side.resolve()==side and
            side.stat().st_size<=4*1024**2 and
            hashlib.sha256(side.read_bytes()).hexdigest()==meta['floor_mask_sha256'] and
            hashlib.sha256((folder/('overview.png' if meta.get('zones') else 'map.png')).read_bytes()).hexdigest()==meta['sha256']):
        mask=QImage(str(side))
        if not mask.isNull() and mask.size()==image.size():
            view=raw.copy()
            view[(view==205)&(gray_pixels(mask)>0)]=253
            return view
    # Historical maps have no evidence layer. Infer only the interior of
    # their observed footprint, without writing to the user's archive.
    from atlas_grid import floor_pixels
    return floor_pixels(raw,step=meta.get('display_step',1),layers=True)

class Plan(QWidget):
    def __init__(self):
        super().__init__()
        self.setMinimumSize(165,135);self.clear()
    def clear(self):
        self.compare=False;self.zones=0
        self._wall_view=None
        self.frame=None;self.arrow=None;self.when=0;self.final=False;self.cell_step=1
        self.home()
        self.hint='开始建图后显示二维预览'
        self.update()
    def home(self):
        self.zoom=1.;self.shift=QPointF();self.drag=None;self.update()
    def scale(self,factor,anchor=None):
        anchor=anchor or QPointF(self.rect().center())
        old=self.zoom;self.zoom=max(1.,min(12.,self.zoom*factor))
        delta=anchor-QPointF(self.rect().center())
        self.shift=delta+(self.shift-delta)*(self.zoom/old) if self.zoom>1 else QPointF()
        self.update()
    def wheelEvent(self,e):
        self.scale(1.22 if e.angleDelta().y()>0 else 1/1.22,e.posF());e.accept()
    def compare_grid(self,enabled):
        self.compare=enabled
        palette=NAV_COLORS if enabled else COLORS
        if self.frame is not None:self.frame.setColorTable(palette)
        if self._wall_view is not None:self._wall_view[1].setColorTable(palette)
        self.update()
    def mousePressEvent(self,e):
        if e.button()==Qt.RightButton:self.compare_grid(True)
        elif e.button()==Qt.LeftButton:self.drag=e.localPos()
    def mouseMoveEvent(self,e):
        if self.drag is not None and self.zoom>1.:
            self.shift+=e.localPos()-self.drag;self.drag=e.localPos();self.update()
    def mouseReleaseEvent(self,e):
        if e.button()==Qt.RightButton:self.compare_grid(False)
        self.drag=None
    def hideEvent(self,e):
        if self.compare:self.compare_grid(False)
        self.drag=None
        super().hideEvent(e)
    def mouseDoubleClickEvent(self,e):self.home()
    def show_grid(self,data,w,h,arrow=None):
        image=QImage(data,w,h,w,QImage.Format_Indexed8).copy()
        image.setColorTable(NAV_COLORS if self.compare else COLORS)
        self._wall_view=None
        self.frame=image;self.arrow=arrow;self.when=time.monotonic()
        self.final=arrow is None;self.update()
    def load(self,folder,subdir='navigation'):
        if subdir not in ('navigation','navigation_10cm','navigation_10cm_v2','navigation_10cm_v3','navigation_10cm_v4'):raise ValueError('导航目录无效')
        meta=json.loads((folder/subdir/'quality.json').read_text())
        self.zones=len(meta.get('zones',[]))
        image=QImage(str(folder/subdir/('overview.png' if self.zones else 'map.png')))
        if image.isNull():raise ValueError('无法打开栅格')
        pixels=read_floor(folder/subdir,meta,image)
        self.cell_step=meta.get('display_step',1)
        # Keep user zoom on the live-to-final handoff. History selection
        # clears the old view before loading an unrelated survey.
        if self.frame is None or self.final or self.zoom<=1.:
            self.home()
        else:
            self.drag=None
        self.show_grid(pixels.tobytes(),image.width(),image.height())
    def _draw_grid(self,p,x,y,scale):
        frame=self.frame
        a,b=frame.width(),frame.height()
        ratio=p.device().devicePixelRatioF()
        if scale*ratio>=1.:
            p.drawImage(QRectF(x,y,scale*a,scale*b),frame)
            return
        # Match the display's physical pixel boundaries. Compute the crop in
        # the full image coordinate system so clipping never re-bins a wall.
        ox,oy=round(x*ratio),round(y*ratio)
        w=min(a,max(1,round((x+scale*a)*ratio)-ox))
        h=min(b,max(1,round((y+scale*b)*ratio)-oy))
        l,t=max(0,-ox),max(0,round(31*ratio)-oy)
        r=min(w,round(self.width()*ratio)-ox)
        d=min(h,round((self.height()-31)*ratio)-oy)
        if l>=r or t>=d:return
        key=(w,h,l,t,r,d)
        if self._wall_view is None or self._wall_view[0]!=key:
            bits=frame.constBits()
            bits.setsize(frame.sizeInBytes())
            raw=np.frombuffer(bits,'u1').reshape(b,frame.bytesPerLine())[:,:a]
            out=_pool_walls(raw,w,h,(l,t,r,d))
            pic=QImage(out.tobytes(),r-l,d-t,r-l,QImage.Format_Indexed8).copy()
            pic.setColorTable(NAV_COLORS if self.compare else COLORS)
            self._wall_view=(key,pic)
        p.drawImage(QRectF((ox+l)/ratio,(oy+t)/ratio,(r-l)/ratio,(d-t)/ratio),self._wall_view[1])
    def paintEvent(self,event):
        p=QPainter(self)
        try:
            w,h=self.width(),self.height()
            p.fillRect(self.rect(),QColor('#0a1824'))
            p.setPen(QColor('#153041'))
            for x in range(0,w,32):p.drawLine(x,0,x,h)
            for y in range(0,h,32):p.drawLine(0,y,w,y)
            p.setFont(font(14,True));p.setPen(QColor('#8bf9d9'))
            label=('分区总览' if self.zones else '二维地图') if self.final else '二维预览'
            if self.compare:label='原始栅格'
            p.drawText(15,24,label+'    /    %d cm'%(10*self.cell_step))
            if self.frame is None:
                p.setPen(QColor('#9ab8c7'));p.drawText(self.rect(),Qt.AlignCenter,self.hint);return
            a,b=self.frame.width(),self.frame.height()
            scale=self.zoom*min((w-24)/a,(h-70)/b)
            # A drag cannot leave the entire map outside the viewport.
            mx=max(0.,(scale*a-w)/2+max(0,w*.32))
            my=max(0.,(scale*b-h)/2+max(0,h*.32))
            self.shift=QPointF(max(-mx,min(mx,self.shift.x())),max(-my,min(my,self.shift.y())))
            x,y=(w-scale*a)/2+self.shift.x(),(h-scale*b)/2+self.shift.y()
            p.save();p.setClipRect(0,31,w,h-62)
            self._draw_grid(p,x,y,scale)
            if self.arrow:
                u,v,dx,dy=self.arrow
                p.save();p.setRenderHint(QPainter.Antialiasing)
                p.translate(x+u*scale,y+v*scale);p.rotate(math.degrees(math.atan2(dy,dx)))
                p.setPen(QPen(QColor('#092030'),1.5));p.setBrush(QColor('#ffc06b'))
                p.drawPolygon(QPolygonF([QPointF(12,0),QPointF(-8,-8),QPointF(-4,0),QPointF(-8,8)]))
                p.restore()
            p.restore();p.setFont(font(13))
            names=('障碍','空闲','未知') if self.compare else ('障碍','地面','图外')
            for i,(label,c) in enumerate(zip(names,('#76f5ce','#264558','#0a1824'))):
                x=16+67*i;p.setPen(QColor('#6f95a5'));p.setBrush(QColor(c))
                p.drawRect(x,h-23,10,10);p.setPen(QColor('#bdd3df'));p.drawText(x+16,h-13,label)
            if w>308:
                p.setPen(QColor('#ffc683'))
                text='待核对' if self.final else ('暂停更新' if time.monotonic()-self.when>.9 else '累计预览')
                p.drawText(w-77,24,text)
                if w>=360 and not self.compare:
                    p.setPen(QColor('#9ab8c7'));p.drawText(w-138,h-13,'按住右键看原始格')
        finally:p.end()

class Hybrid:
    def __init__(self,win,bar,row,button):
        self.shared=None;self.sent=None;self.surface_frames=0
        self.win=win;self.view=Plan()
        self.view.setToolTip('图内未确认障碍的区域统一显示为地面，不代表可通行。按住右键查看原始栅格，深色为未知。导航按 10 cm 保存，大图总览按比例缩小。')
        self.proc=None;self.sock=None;self.pending=None;self.retry=0;self.seq=0
        self.relief=0;self.warm_until=0;self.pauses=0
        self.last=0;self.stamp=0;self.epoch=None;self.cache=None;self.next=0
        self.latency=deque(maxlen=120);self.cpu=deque(maxlen=120);self.received=0
        self.rows=[];self.group=QButtonGroup(win)
        self.job=None;self.progress=0;self.closing=False;self.target=None
        for i,name in enumerate(['三维','二维','双视图']):
            b=button(name,lambda checked,j=i:self.set_mode(j),36)
            b.setCheckable(True);b.setFocusPolicy(Qt.NoFocus)
            b.setStyleSheet('padding:0 8px;border-radius:7px;font-size:14px')
            self.group.addButton(b);self.rows.append(b);bar.addWidget(b)
        self.history=button('历史转图',self.select,36,'从云图会话重建 10 cm 导航图，新图另存为 _10cm_v4，保留默认地图。')
        self.history.setStyleSheet('padding:0 9px;font-size:14px')
        self.history.setFocusPolicy(Qt.NoFocus);bar.addWidget(self.history)
        row.addWidget(win.scene,3);row.addWidget(self.view,2)
        self.set_mode(2)
    def set_mode(self,index):
        self.mode=index;self.rows[index].setChecked(True)
        if hasattr(self.win,'help'):
            for ctrl in [self.win.topbutton,self.win.follow,self.win.cut,self.win.clean,self.win.tint]:ctrl.setVisible(index!=1)
            self.win.help.setText('滚轮缩放   /   双击复位   /   按住右键查看原始栅格' if index==1 else '左键旋转   /   右键平移   /   滚轮缩放')
        self.view.setVisible(index!=0);self.win.scene.setVisible(index!=1)
        if index!=1:self.win.scene.request()
    def metrics(self):
        def p95(a):return round(sorted(a)[int(.95*(len(a)-1))],3) if a else 0
        return dict(surface_frames=self.surface_frames,preview_pauses=self.pauses,preview_frames=self.received,preview_compute_ms95=p95(self.cpu),preview_send_ms95=p95(self.latency))
    def end_session(self):
        self.disconnect()
        if self.cache is not None:
            self.cache.cleanup();self.cache=None
    def cache_path(self):
        return str(Path(self.cache.name)/'survey.sqlite')
    def disconnect(self):
        self.sent=None
        if self.shared is not None:self.shared.close();self.shared=None
        if self.sock:self.sock.close()
        self.sock=None;self.pending=None
        if self.proc:
            proc=self.proc;self.proc=None
            def reap():
                if proc.poll() is None:proc.terminate()
                proc.wait()
            import threading
            threading.Thread(target=reap,daemon=True).start()
    def connect(self):
        if self.cache is None:
            self.cache=tempfile.TemporaryDirectory(prefix='.atlas-preview-',dir=LOGDIR)
        self.sock,peer=socket.socketpair(type=socket.SOCK_SEQPACKET)
        self.sock.setblocking(False)
        shared_fd=os.memfd_create('atlas-static-snapshot',os.MFD_CLOEXEC)
        try:
            os.ftruncate(shared_fd,220000*13+72000*12)
            self.shared=mmap.mmap(shared_fd,220000*13+72000*12)
            env=dict(os.environ,OPENBLAS_NUM_THREADS='1',OMP_NUM_THREADS='1')
            with (LOGDIR/'hybrid.log').open('ab') as log:
                self.proc=subprocess.Popen([sys.executable,'-Bu',str(LIB/'atlas_grid.py'),'preview',str(peer.fileno()),self.cache_path(),str(shared_fd)],
                    env=env,pass_fds=(peer.fileno(),shared_fd),start_new_session=True,
                    stdin=subprocess.DEVNULL,stdout=log,stderr=subprocess.STDOUT)
        finally:
            os.close(shared_fd);peer.close()
    def update(self,now):
        f=self.win.f
        gap=now-self.last;self.last=now
        self.history.setEnabled(not (f.active or self.win.finishing or self.busy()))
        if self.busy():
            self.win.msg.setText('三维原图已保留   ·   后台生成导航地图   %d%%'%self.progress)
            if not f.active:self.win.go.setEnabled(False)
        if not f.active or self.win.finishing:
            if self.sock:self.disconnect()
            if self.cache and not (self.win.finishing or self.busy()):self.end_session()
            return
        if self.epoch is not f.epoch:
            self.end_session();self.view.clear();self.view.hint='等待关键帧'
            self.epoch=f.epoch;self.received=0;self.relief=0;self.warm_until=0;self.pauses=0;self.stamp=0;self.retry=0
        if now<self.retry:return
        try:self.pump(f,now,gap)
        except Exception as exc:
            print('PREVIEW paused',repr(exc),flush=True);self.disconnect();self.retry=now+3
            self.view.hint='预览重连中 · 三维建图继续';self.view.when=0;self.view.update()
    def pump(self,f,now,gap):
        # Worker imports can outlast the first pose. Drain a pending
        # reply, but never transmit stale data. During initial startup
        # recover on a fresh observation, not a one-second pose timeout.
        # A slow GUI tick always retains the normal backpressure.
        if f.frames and not self.warm_until:self.warm_until=now+.45
        stale=now-f.pose_time>.16 or now-f.scan.received>.17
        if f.frames and (gap>.145 or (stale and now>=self.warm_until)):
            if self.relief<=now:self.pauses+=1
            self.relief=now+1.
        if self.pending:
            try:packet=self.sock.recv(190000)
            except BlockingIOError:
                if now-self.pending>2:raise TimeoutError()
                return
            seq,w,h,u,v,dx,dy,cost=struct.unpack_from('<III5f',packet)
            self.pending=None
            if self.seq!=seq or len(packet)!=36+w*h:raise ValueError('preview packet')
            self.cpu.append(cost);self.received+=1
            self.view.cell_step=struct.unpack_from('<I',packet,len(packet)-4)[0]
            self.view.show_grid(packet[32:-4],w,h,(u,v,dx,dy))
        scan=f.scan
        if self.view.arrow and now-self.view.when>.9:self.view.update()
        if stale:return
        if now<max(self.next,self.relief) or not f.frames or scan.stamp<=self.stamp or now-scan.received>.25:return
        if gap>.15 or now-f.pose_time>.20:
            self.next=now+.45;return
        if not self.sock:self.connect()
        # Bounded decimated copy, never enqueue a second scan.
        start=time.perf_counter()
        self.seq+=1
        sample=getattr(f,'grid_input',None)
        if sample is None:
            pos,axis=scan.pos,scan.axis
            rot,trans=f.tf
        else:
            source,pos,axis,rot,trans=sample
            if source is not scan:return
        # One immutable static-map snapshot per request. Never transmit the
        # raw-cloud alternative when the operator toggles the 3-D overlay.
        snap=getattr(f,'dynamic_snapshot',None)
        n=0
        if snap is not None and snap.cloud is f.opt and len(snap.cloud)<=220000:
            n=len(snap.cloud)
            if self.sent is not snap:
                if self.sent is None or self.sent.cloud is not snap.cloud:
                    np.ndarray((n,3),'<f4',buffer=self.shared)[:]=snap.cloud
                np.ndarray((n,),'?',buffer=self.shared,offset=220000*12)[:]=snap.keep
                self.sent=snap
            self.surface_frames+=1
        # Keep the paired observation. The on-screen 3-D denoiser must
        # never silently remove a beam endpoint from the navigation grid.
        paired=getattr(scan,'original',None)
        if paired is None:paired=scan.cloud
        count=min(len(paired),72000)
        np.ndarray((count,3),'<f4',buffer=self.shared,offset=220000*13)[:]=paired[:count]
        header=struct.pack('<II17fQII',self.seq,4,*pos,*axis[:2],*rot.flat,*trans,scan.stamp,n,count)
        try:self.sock.send(header)
        except BlockingIOError:return
        self.stamp=scan.stamp;self.pending=now
        self.latency.append((time.perf_counter()-start)*1000)
        self.next=now+(.45 if gap>.12 or (self.cpu and self.cpu[-1]>18) else .23)
    def busy(self):
        return self.job is not None
    def select(self):
        if self.busy() or self.win.f.active or self.win.finishing:return
        self.win.keyboard.cancel()
        text=QFileDialog.getExistingDirectory(self.win,'选择云图会话目录',str(ROOT/'maps'))
        if not text:return
        path=Path(text)
        if path.parent!=ROOT/'maps' or path.is_symlink():
            self.win.tell('请直接选择地图目录下的一个云图会话',10);return
        self.win.frozen=False;self.win.f.reset();self.win.last_secs=0
        self.set_mode(1);self.view.clear();self.view.hint='正在检查历史会话'
        self.generate(path)
    def generate(self,folder):
        self.disconnect()
        use_cache=bool(self.cache and self.epoch is not None and self.win.frozen and getattr(self.win.f,'folder',None)==folder)
        self.target=folder;self.progress=0
        self.win.go.setEnabled(False);self.history.setEnabled(False)
        job=QProcess(self.win);self.job=job
        env=QProcessEnvironment.systemEnvironment()
        for k in ('OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS'):env.insert(k,'1')
        job.setProcessEnvironment(env)
        job.setStandardErrorFile(str(LOGDIR/'hybrid-export.log'),QIODevice.Append)
        self.result=None;self.error=''
        job.readyReadStandardOutput.connect(self.read)
        job.finished.connect(lambda code,status:self.complete(job,code))
        job.errorOccurred.connect(lambda err:self.complete(job,2) if err==QProcess.FailedToStart else None)
        job.start(sys.executable,['-Bu',str(LIB/'atlas_grid.py'),'export',folder.name]+([self.cache_path()] if use_cache else []))
        self.watch=(time.monotonic(),0)
        QTimer.singleShot(60000,lambda:self.timeout(job))
    def timeout(self,job):
        if self.job is job:
            if self.progress!=self.watch[1]:self.watch=(time.monotonic(),self.progress)
            if time.monotonic()-self.watch[0]<600:
                QTimer.singleShot(60000,lambda:self.timeout(job));return
            self.error='转换超时，可用历史转图重试'
            job.kill()
    def read(self):
        while self.job and self.job.canReadLine():
            line=bytes(self.job.readLine()).decode('utf8','replace').strip()
            if line.startswith('PROGRESS '):self.progress=int(line[9:])
            if line.startswith('RESULT '):self.result=json.loads(line[7:])
            if line.startswith('FAILED '):self.error=line[7:]
    def complete(self,job,code):
        if self.job is not job:return
        self.read();self.job=None;job.deleteLater();self.end_session()
        if not code and self.result:
            try:self.view.load(self.target,self.result.get("subdir","navigation"))
            except Exception:traceback.print_exc()
            r=self.result
            note=('已加入地图库 · '+r['status']+' · 使用前请核对定位' if r['catalog'] else '已生成二维图 · '+r['status'])
            self.win.tell(note,35)
        else:
            self.view.hint='转换未完成';self.view.when=0;self.view.update()
            self.win.tell('原始地图保留 · 导航图未生成  '+(self.error or '请检查导出日志'),35)
        if self.closing or self.win.shutting:QTimer.singleShot(0,self.win.close)
        else:self.win.tick()
