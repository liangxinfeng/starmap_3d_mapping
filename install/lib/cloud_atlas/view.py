"""Low-latency point-cloud view. All camera motion is display-only."""
import ctypes as C
import math,time
from functools import lru_cache
from pathlib import Path
from PyQt5.QtCore import Qt,QPointF,QRectF,QTimer,pyqtSignal,QLineF
from PyQt5.QtGui import QFont,QImage,QPainter,QPen,QColor,QPolygonF,QLinearGradient,QRadialGradient
from PyQt5.QtWidgets import QWidget
import numpy as np

MINT='#63f4d1'; WHITE='#edf6ff'; MUTED='#89a3b9'; LINE='#254158'
BANDS=('#ff755c','#ffc352','#55edbc','#43c5ff','#b09aff')
# Map-frame elevations in metres. Fixed breakpoints avoid colour pumping as
# the map expands. The 352 lidar is about 0.17 m above its local floor.
HEIGHTS=(-1.,-.24,-.16,.00,.40,.88,1.35,1.82,2.29,2.60,3.20,4.10)
HEIGHT=('#223c95','#235dbd','#2975d6','#2499f2','#20c1f4','#17d9c2',
        '#63df96','#d5d976','#ffa966','#c089df','#8468d0','#5e559f')
OPACITY=(105,135,153,185,212,216,212,210,211,158,115,95)
@lru_cache(maxsize=48)
def font(size=15,bold=False,mono=False):
    f=QFont('DejaVu Sans Mono' if mono else 'Noto Sans CJK SC')
    f.setPixelSize(size);f.setWeight(QFont.Bold if bold else QFont.Normal)
    return f
def label(p,x,y,text,color=WHITE,size=14,bold=False,mono=False):
    p.setPen(QColor(color));p.setFont(font(size,bold,mono));p.drawText(QPointF(x,y),text)
def stroke(p,a,b,color,width=1):
    p.setPen(QPen(QColor(color),width));p.drawLine(QPointF(*a),QPointF(*b))
def plate(p,x,y,w,h):
    p.setBrush(QColor(6,18,30,234));p.setPen(QPen(QColor(LINE),1))
    p.drawRoundedRect(QRectF(x,y,w,h),10,10)
def dot(p,x,y,r,color):
    p.setBrush(QColor(color));p.setPen(Qt.NoPen);p.drawEllipse(QPointF(x,y),r,r)
def colors(strings,alpha=255,n=None):
    rgb=np.asarray([QColor(c).getRgb()[:3] for c in strings],np.float32)
    if n:
        rgb=np.array([np.interp(np.linspace(0,1,n),np.linspace(0,1,len(c)),c) for c in rgb.T]).T
    r,g,b=(rgb*(alpha/255)).astype(np.uint32).T
    return np.ascontiguousarray((np.uint32(alpha<<24))|(r<<16)|(g<<8)|b)
def elevations():
    # 1 cm steps, premultiplied for QImage. Live returns keep the same hue
    # as the matching wall; lift their value instead of adding a second rainbow.
    values=np.arange(512)*.01-1.
    stops=np.array([QColor(s).getRgb()[:3] for s in HEIGHT],float)
    rgb=np.array([np.interp(values,HEIGHTS,c) for c in stops.T])
    alpha=np.interp(values,HEIGHTS,OPACITY)
    def encode(col,opacity):
        a=np.rint(opacity)
        r,g,b=np.rint(np.clip(col,0,255)*a/255.).astype(np.uint32)
        return np.ascontiguousarray((a.astype(np.uint32)<<24)|(r<<16)|(g<<8)|b)
    return (encode(rgb,alpha),encode(rgb*1.12+np.array([[15],[15],[8]]),np.minimum(221,alpha+18)),
            encode(rgb,alpha*.64))
BASE,LIVE,DIM=elevations()
RANGE=colors(BANDS,235)
project=C.CDLL(str(Path(__file__).with_name('libcloud_atlas_draw.so'))).atlas_project
project.restype=None
project.argtypes=[C.c_void_p,C.c_size_t,C.c_void_p,C.c_float,C.c_float,C.c_float,
                  C.c_void_p,C.c_void_p,C.c_int,C.c_int,C.c_int]

class Layer:
    def __init__(self):
        self.data=None;self.image=None;self.camera=None;self.mode=None
    def draw(self,p,cloud,mode,where,mat,origin,w,h,size,cut,cache):
        if not len(cloud):return
        if self.data is not cloud or mode!=self.mode:
            self.data=np.ascontiguousarray(cloud,dtype=np.float32)
            assert self.data.ndim==2 and self.data.shape[1]==3
            if mode=='range':
                delta=self.data-where
                dist2=np.einsum('ij,ij->i',delta,delta)
                self.rgb=RANGE[np.searchsorted((4.,16.,49.,144.),dist2,side='right')]
            else:
                ix=np.clip((self.data[:,2]+1.)*100+.5,0,511).astype(np.int32)
                self.rgb=(BASE if mode=='base' else DIM if mode=='dim' else LIVE)[ix]
            self.mode=mode;self.camera=None
        pad=56 if cache else 0
        key=(w,h,mat.tobytes(),size,cut)
        if self.camera==key:
            shift=origin-self.anchor
            if max(abs(shift))<=pad:
                p.drawImage(round(float(shift[0]))-pad,round(float(shift[1]))-pad,self.image)
                return
        self.camera=key;self.anchor=origin
        w+=pad*2;h+=pad*2
        if self.image is None or self.image.width()!=w or self.image.height()!=h:
            self.image=QImage(w,h,QImage.Format_ARGB32_Premultiplied)
        self.image.fill(0)
        project(self.data.ctypes.data,len(self.data),mat.ctypes.data,
                origin[0]+pad,origin[1]+pad,2.35 if cut else 1e6,
                self.rgb.ctypes.data,int(self.image.bits()),w,h,size)
        p.drawImage(-pad,-pad,self.image)

class Scene(QWidget):
    arrived=pyqtSignal()
    def __init__(self,parent):
        super().__init__(parent)
        self.clean=True
        self.setAttribute(Qt.WA_OpaquePaintEvent)
        self.f=parent.f;self.window_ui=parent
        self.cut=True;self.follow=True;self.drag=None;self.mode=0
        self.last_paint=0;self.last_id=None;self.display_ms=None
        self.bg=None;self.map_layer=Layer();self.live_layer=Layer()
        self.anchor=None;self.mark=0;self.road_data=None
        self.frame_timer=QTimer(self);self.frame_timer.setSingleShot(True)
        self.frame_timer.setTimerType(Qt.PreciseTimer);self.frame_timer.timeout.connect(self.update)
        self.arrived.connect(self.request,Qt.QueuedConnection)
        self.f.notify=self.arrived.emit
        self.home()
        self.setCursor(Qt.OpenHandCursor)
    def request(self):
        if self.frame_timer.isActive():return
        remaining=.016-(time.monotonic()-self.last_paint)
        if remaining<=0:self.update()
        else:self.frame_timer.start(max(1,math.ceil(remaining*1000)))
    def home(self):
        self.yaw=-.42;self.elev=.86;self.zoom=1.10;self.goal=self.zoom
        self.pan=np.zeros(2);self.follow=True;self.anchor=None;self.request()
    def top(self):
        self.elev=math.pi/2;self.yaw=0;self.request()
    def mousePressEvent(self,e):
        self.drag=e.pos();self.setCursor(Qt.ClosedHandCursor)
    def mouseMoveEvent(self,e):
        if self.drag is None:return
        delta=e.pos()-self.drag;self.drag=e.pos()
        if e.buttons()&Qt.RightButton or e.modifiers()&Qt.ShiftModifier:
            self.pan+=[delta.x(),delta.y()]
        else:
            self.elev=max(.10,min(math.pi/2,self.elev-delta.y()*.006))
            self.yaw+=delta.x()*.006
        self.request()
    def mouseReleaseEvent(self,e):
        self.drag=None;self.setCursor(Qt.OpenHandCursor);self.request()
    def wheelEvent(self,e):self.scale(1.14**(e.angleDelta().y()/120))
    def scale(self,v):self.goal=max(.08,min(18,self.goal*v));self.request()
    def camera(self,pos,k,dt):
        # Ease only the viewport. All measured points, trajectory and heading share
        # the same map frame; never extrapolate the position or invent intermediate scans.
        target=pos if self.follow else np.zeros(3)
        if self.anchor is None or np.linalg.norm(target-self.anchor)>.65:self.anchor=target.copy()
        delta=target-self.anchor
        if np.linalg.norm(delta)*k>.35:
            self.anchor=self.anchor+delta*(1-math.exp(-dt/.036));self.request()
        else:self.anchor=target.copy()
        return self.anchor
    def background(self,p,w,h,loc,proj,origin,k,se):
        if self.bg is None or self.bg.size()!=self.size():
            self.bg=QImage(w,h,QImage.Format_RGB32)
            q=QPainter(self.bg)
            grad=QRadialGradient(w/2,h*.48,max(w,h)*.65)
            grad.setColorAt(0,QColor('#0b1d30'));grad.setColorAt(.70,QColor('#081422'));grad.setColorAt(1,QColor('#07121e'))
            q.fillRect(self.rect(),grad);q.end()
        p.drawImage(0,0,self.bg)
        step=1. if k>=20 else 5. if k>=6 else 10.
        span=min(135,math.ceil((max(w,h)+np.linalg.norm(self.pan)*2)/max(k,.1)/max(.3,se)/step)+3)
        xx,yy=[round(v/step)*step for v in loc[:2]];r=span*step
        ox,oy=origin
        a,b,_,d,e,_=proj.ravel().tolist()
        ax=float(ox)+a*xx+b*yy;ay=float(oy)+d*xx+e*yy
        grid=[[],[],[]]
        for i in range(-span,span+1):
            u=i*step
            for x,y,dx,dy,v in ((ax+a*u,ay+d*u,b*r,e*r,xx+u),(ax+b*u,ay+e*u,a*r,d*r,yy+u)):
                grid[2 if v==0 else 1 if v%(step*5)==0 else 0].append(QLineF(x-dx,y-dy,x+dx,y+dy))
        for group,col in zip(grid,('#0f2131','#152d41','#1d3c50')):
            p.setPen(QPen(QColor(col),1));p.drawLines(group)
    def trail(self,p,proj,origin,px,py):
        data=self.f.trail
        if len(data)<2:return
        if self.road_data is not data or not np.array_equal(self.road_proj,proj):
            self.road_data=data;self.road_proj=proj
            road=data@proj.T
            run=np.cumsum(np.linalg.norm(np.diff(data,axis=0),axis=1)[::-1])
            count=min(len(road),2+int(np.searchsorted(run,3.0)))
            poly=[QPointF(float(x),float(y)) for x,y in road]
            self.poly=QPolygonF(poly);self.recent=QPolygonF(poly[-count:])
        p.save();p.translate(*map(float,origin))
        recent=QPolygonF(self.recent);recent.append(QPointF(px-origin[0],py-origin[1]))
        for line,color,lw in [(self.poly,'#71051526',3.0),(self.poly,'#8592afcb',1.15),
                              (recent,'#c008182a',4.2),(recent,'#ffc27d',2.1)]:
            p.setPen(QPen(QColor(color),lw,Qt.SolidLine,Qt.RoundCap,Qt.RoundJoin));p.drawPolyline(line)
        p.restore()
    def car(self,p,px,py,axis,mat):
        p.save();p.translate(px,py)
        dot(p,0,0,22,'#dc03101d')
        p.setBrush(QColor('#092838'));p.setPen(QPen(QColor('#a7f5ef'),1.6));p.drawEllipse(QPointF(),17,17)
        dx,dy=mat@axis;p.rotate(90+math.degrees(math.atan2(dy,dx)))
        p.setPen(Qt.NoPen);p.setBrush(QColor('#e1fffa'))
        p.drawPolygon(QPolygonF([QPointF(0,-12),QPointF(9,9),QPointF(0,5),QPointF(-9,9)]))
        p.restore()
    def legend(self,p,w,h,mode):
        x=w-384;y=h-70
        plate(p,x,y,362,48)
        label(p,x+16,y+29,'距离  m' if mode=='range' else '高度  m',WHITE,14,True)
        if mode=='range':
            for j,(col,txt) in enumerate(zip(BANDS,('<2','2–4','4–7','7–12','12+'))):
                px=x+85+53*j
                p.fillRect(QRectF(px,y+11,49,5),QColor(col))
                label(p,px+24-4*len(txt),y+36,txt,WHITE,13,True,True)
        else:
            grad=QLinearGradient(x+85,0,x+346,0)
            for z,col in zip(HEIGHTS,HEIGHT):
                if -.24<=z<=3.20:grad.setColorAt(min(1.,(z+.24)/3.44),QColor(col))
            p.fillRect(QRectF(x+85,y+11,261,6),grad)
            for z,t in ((0,'0'),(.5,'0.5'),(1,'1'),(1.5,'1.5'),(2,'2'),(3,'3+')):
                label(p,x+85+261*(z+.24)/3.44-len(t)*3.7,y+36,t,WHITE,12,True,True)
    def heads_up(self,p,w,h,k,mat,front,frozen,mode,stale):
        title='已归档' if frozen else '扫描延迟' if stale else '已建地图' if mode=='base' else '实时扫描' if front else '雷达预览'
        history=front and not frozen and mode!='base'
        plate(p,22,20,261 if history else 168,44)
        dot(p,41,42,4,'#ffad67' if stale else MINT if self.window_ui.fresh or frozen else MUTED)
        label(p,54,48,title,WHITE,16,True)
        label(p,139,47,'2D' if self.elev>1.56 else '3D',MINT,15,True,True)
        if history:
            for i,col in enumerate((HEIGHT[3],HEIGHT[5],HEIGHT[8])):
                p.fillRect(QRectF(179+i*4,39-i*2,3,8+i*2),QColor(col))
            label(p,199,47,'已建地图','#c5d7e9',14)
        kb=getattr(self.window_ui,'keyboard',None)
        if kb and kb.arm and kb.arm==kb.d.get('arm') and w>=810:
            keys=kb.pressed
            def pair(a,b,l,r):return '' if (a in keys)==(b in keys) else l if a in keys else r
            movement=' '.join(filter(None,[pair('W','S','前进','后退'),pair('Q','E','左移','右移'),pair('A','D','左转','右转')]))
            vx,vy,wz=kb.d.get('speed',(0,0,0))
            readout=movement or ('减速中' if math.hypot(vx,vy)>.01 or abs(wz)>.02 else '驾驶就绪')
            x=max(296,w/2-167)
            plate(p,x,20,334,44);dot(p,x+19,42,4,MINT)
            label(p,x+32,47,readout,MINT,14,True)
            label(p,x+144,47,f'{math.hypot(vx,vy):.2f} m/s  {abs(wz):.2f} rad/s',WHITE,14,True,True)
        gx,gy=w-69,74
        p.setBrush(QColor(9,22,35,205));p.setPen(QPen(QColor('#29435a'),1));p.drawEllipse(QPointF(gx,gy),45,45)
        for j,col in enumerate(['#ffae84',MINT,'#72aaff']):
            v=mat[:,j]
            if np.linalg.norm(v)<.2:continue
            stroke(p,(gx,gy),(gx+v[0]*27,gy+v[1]*27),col,2)
            label(p,gx+v[0]*36-4,gy+v[1]*36+5,'XYZ'[j],col,12,True,True)
        unit=max(v for v in [.01,.02,.05,.1,.2,.5,1,2,5,10,20,50,100] if v*k<=100)
        plate(p,22,h-69,173,46)
        stroke(p,(38,h-43),(38+unit*k,h-43),MUTED,2)
        for a in [38,38+unit*k]:stroke(p,(a,h-50),(a,h-42),MUTED,2)
        label(p,150,h-41,f'{unit:g}m',WHITE,13,True,True)
        self.legend(p,w,h,mode)
    def paintEvent(self,event):
        now=time.monotonic();dt=max(.005,min(.034,now-self.last_paint));self.last_paint=now
        w,h=self.width(),self.height()
        if w<1 or h<1:return
        frozen=self.window_ui.frozen or self.window_ui.finishing
        front=self.f.active or frozen
        scan=self.f.scan if front else self.f.preview_scan
        cloud=scan.cloud if self.clean or scan.original is None else scan.original
        opt=self.f.opt if self.clean else getattr(self.f,'raw_opt',self.f.opt)
        pos,axis=scan.pos,scan.axis
        stale=bool(scan.stamp and not frozen and now-scan.received>.45)
        if abs(self.goal-self.zoom)>.0005*self.zoom:
            self.zoom+=(self.goal-self.zoom)*(1-math.exp(-dt/.038));self.request()
        else:self.zoom=self.goal
        c,s=math.cos(self.yaw),math.sin(self.yaw)
        ce,se=math.cos(self.elev),math.sin(self.elev)
        mat=np.array([[s,-c,0],[-c*se,-s*se,-ce]],np.float32)
        k=min(w/15.4,h/13.4)*self.zoom;proj=np.ascontiguousarray(mat*k,dtype=np.float32)
        loc=self.camera(pos,k,dt)
        origin=np.array([w*.5,h*.545])+self.pan-(proj@loc)
        px,py=origin+proj@pos
        mode='height' if frozen else ('height','range','base')[self.mode if front or self.mode!=2 else 0]
        p=QPainter(self)
        try:
            self.background(p,w,h,loc,proj,origin,k,se)
            p.setRenderHint(QPainter.Antialiasing,True)
            for radius in (2,4,7):
                d=k*radius
                pen=QPen(QColor('#21475b'),1);pen.setDashPattern([3.,7.]);p.setPen(pen)
                p.drawEllipse(QRectF(px-d,py-d*se,2*d,2*d*se))
            if front:
                self.map_layer.draw(p,opt,'dim' if mode=='range' else 'base',pos,proj,origin,w,h,
                                    2 if k>=38 else 1,self.cut,True)
            if not frozen and not stale and mode!='base':
                self.live_layer.draw(p,cloud,mode,pos,proj,origin,w,h,
                                     3 if k>=100 else 2 if k>=28 else 1,self.cut,False)
            if front:self.trail(p,proj,origin,px,py)
            if (scan.stamp and not stale) or frozen:self.car(p,px,py,axis,mat)
            self.heads_up(p,w,h,k,mat,front,frozen,mode,stale)
            if (not scan.stamp or stale or mode=='base' or frozen) and not (front and len(opt)):
                p.setPen(QColor(MUTED));p.setFont(font(18,True))
                p.drawText(self.rect(),Qt.AlignCenter,'等待实时扫描' if stale or not front else '等待优化地图' if mode=='base' else '正在对齐重力方向')
        finally:p.end()
        if not frozen and scan.stamp and self.last_id!=scan.stamp:
            age=(time.time_ns()-scan.stamp)/1e6
            self.display_ms=round(age) if 0<=age<=2000 else None
            self.last_id=scan.stamp

