"""Depth-aware display only. Geometric surface hints are not semantic labels."""
import math
import numpy as np
from PyQt5 import QtWidgets as W, QtCore as C, QtGui as G
from scipy.spatial import cKDTree
from airy_localization import segment_planes,PlaneColors


def surface_hints(xyz):
    """Bounded local plane analysis in a worker; never changes the saved map."""
    a=np.asarray(xyz,dtype=float).reshape(-1,3)
    a=a[np.isfinite(a).all(axis=1)]
    a=a[::max(1,math.ceil(len(a)/40000))].copy()
    normals=np.zeros_like(a);planar=np.zeros(len(a),dtype=bool)
    if len(a)>=16:
        distances,ids=cKDTree(a).query(a,k=16,workers=1)
        neighbors=a[ids];neighbors-=neighbors.mean(axis=1,keepdims=True)
        cov=np.einsum('nki,nkj->nij',neighbors,neighbors)/16
        eigen,vectors=np.linalg.eigh(cov)
        normals=vectors[:,:,0]
        planar=(eigen[:,0]/np.maximum(eigen[:,1],1e-9)<.18)&(eigen[:,1]>.0004)&(distances[:,-1]<.65)
    floor=None
    if len(a):
        horizontal=planar&(np.abs(normals[:,2])>.92)
        z=a[horizontal,2]
        # A floor candidate must be low, broadly supported, and approximately horizontal.
        z=z[z<=np.percentile(a[:,2],40)]
        if len(z)>=30:
            bins=np.floor(z/.08).astype(int);values,counts=np.unique(bins,return_counts=True)
            chosen=values[np.argmax(counts)];near=horizontal&(np.abs(a[:,2]-(chosen+.5)*.08)<.12)
            if np.count_nonzero(near)>=30:
                spread=np.ptp(a[near,:2],axis=0)
                if np.min(spread)>.7:floor=float(np.median(a[near,2]))
    return a,normals,planar,floor


class Signals(C.QObject):
    ready=C.pyqtSignal(int,object)


class Analyze(C.QRunnable):
    def __init__(self,generation,xyz):
        super().__init__();self.generation=generation;self.xyz=xyz;self.signals=Signals()
    def run(self):
        try:
            dense=np.asarray(self.xyz,dtype=float).reshape(-1,3)
            dense=dense[np.isfinite(dense).all(axis=1)]
            dense=dense[::max(1,math.ceil(len(dense)/150000))]
            result=surface_hints(dense)
            # Extract before rendering decimation: sparse display points alone
            # can leave too few returns per octree cell to identify a wall.
            labels,geometry=segment_planes(dense)
            labels=labels[::max(1,math.ceil(len(dense)/40000))];error=''
        except Exception as e:
            result=surface_hints(self.xyz)
            labels=np.full(len(result[0]),-1,np.int32);geometry=np.empty((0,7));error=str(e)
        self.signals.ready.emit(self.generation,(*result,labels,geometry,error))


class MapView(W.QWidget):
    floorChanged=C.pyqtSignal(object)
    def __init__(self):
        super().__init__();self.xyz=np.empty((0,3));self.path=[];self.position=None
        self.normals=np.empty((0,3));self.planar=np.empty(0,dtype=bool)
        self.floor=None;self.floor_override=None;self.mode='structure';self.show_ground=True
        self.plane_ids=np.empty(0,np.int32);self.plane_colors=PlaneColors();self.plane_count=0;self.plane_error=''
        self.clip_high=True;self.high=2.2;self.point_size=2
        self.setMinimumSize(580,330);self.setFocusPolicy(C.Qt.StrongFocus)
        self.center=np.zeros(3);self.radius=5.;self.yaw=-.65;self.elevation=.60;self.zoom=1.;self.pan=np.zeros(2)
        self.fitted=False;self.drag=None;self.last_mouse=None
        self.generation=0;self.busy=False;self.pending=None;self.job=None
        self.pool=C.QThreadPool(self);self.pool.setMaxThreadCount(1)
    def clear(self):
        self.generation+=1;self.pending=None
        self.xyz=np.empty((0,3));self.normals=np.empty((0,3));self.planar=np.empty(0,dtype=bool)
        self.plane_ids=np.empty(0,np.int32);self.plane_colors=PlaneColors();self.plane_count=0;self.plane_error=''
        self.path=[];self.position=None;self.fitted=False;self.floor=None;self.floorChanged.emit(None);self.update()
    def set_cloud(self,xyz):
        a=np.asarray(xyz);self.pending=(self.generation,a.copy())
        if not self.busy:self._start_pending()
    def _start_pending(self):
        if self.pending is None:return
        generation,xyz=self.pending;self.pending=None;self.busy=True
        self.job=Analyze(generation,xyz);self.job.signals.ready.connect(self._ready);self.pool.start(self.job)
    def _ready(self,generation,result):
        self.busy=False
        if generation==self.generation:
            self.xyz,self.normals,self.planar,self.floor,labels,geometry,self.plane_error=result
            self.plane_ids=self.plane_colors.assign(self.xyz,labels,geometry);self.plane_count=len(geometry)
            self.floorChanged.emit(self.ground_z())
            if not self.fitted and len(self.xyz):self.reset_view()
            self.update()
        self._start_pending()
    def ground_z(self):return self.floor_override if self.floor_override is not None else self.floor
    def set_floor(self,z):self.floor_override=z;self.floorChanged.emit(self.ground_z());self.update()
    def visible(self):
        keep=np.ones(len(self.xyz),dtype=bool);z=self.ground_z()
        if z is not None:
            height=self.xyz[:,2]-z
            if self.clip_high:keep&=(height>=-.2)&(height<=self.high)
            if not self.show_ground:keep&=np.abs(height)>.12
        return keep
    def reset_view(self,top=False):
        self.yaw=0. if top else -.65;self.elevation=math.pi/2 if top else .60
        self.zoom=1.;self.pan[:]=0
        a=self.xyz[self.visible()]
        if len(a):
            lo,hi=np.percentile(a,[2,98],axis=0);self.center=(lo+hi)/2
            camera=(a-self.center)@self.basis().T
            projected_lo,projected_hi=np.percentile(camera[:,:2],[2,98],axis=0)
            extent=np.maximum(np.abs(projected_lo),np.abs(projected_hi))*2
            available=np.array([max(1,self.width()-60),max(1,self.height()-95)])
            self.radius=max(.8,float(np.max(extent/available))*float(np.min(available))*.56);self.fitted=True
        self.update()
    def side_view(self):self.reset_view();self.yaw=0.;self.elevation=.05;self.update()
    def basis(self):
        c,s=math.cos(self.yaw),math.sin(self.yaw);ce,se=math.cos(self.elevation),math.sin(self.elevation)
        return np.array([[c,s,0],[-s*se,c*se,ce],[s*ce,-c*ce,se]])
    def project(self,xyz):
        camera=(np.asarray(xyz)-self.center)@self.basis().T
        scale=min(self.width()-60,self.height()-95)/(2*self.radius)*self.zoom
        return np.column_stack([self.width()/2+self.pan[0]+camera[:,0]*scale,self.height()/2+10+self.pan[1]-camera[:,1]*scale])
    def colors(self):
        a=self.xyz;rgb=np.tile([175.,190.,205.],(len(a),1));z=self.ground_z()
        if not len(a):return rgb
        if self.mode=='planes':
            rgb[:]=[138.,149.,163.]
            if len(self.plane_ids)==len(a):
                classified=self.plane_ids>=0
                # Golden-angle hues are stable for a patch across normal map refreshes.
                hue=(self.plane_ids[classified]*.61803398875+.08)%1
                wave=np.abs((hue[:,None]*6+np.array([0,4,2]))%6-3)
                rgb[classified]=(.28+.72*np.clip(wave-1,0,1))*240
                shade=.78+.22*np.abs(self.normals@np.array([.4,-.5,.77]))
                rgb[classified]*=shade[classified,None]
        elif self.mode=='height':
            h=a[:,2]-(z if z is not None else np.min(a[:,2]));u=np.clip(h/3.,0,1)
            stops=np.array([[74,156,181],[68,199,204],[154,214,117],[255,204,87],[240,116,93]],float)
            v=u*4;lo=np.minimum(v.astype(int),3);f=(v-lo)[:,None]
            rgb=stops[lo]*(1-f)+stops[lo+1]*f
        else:
            nz=np.abs(self.normals[:,2]);vertical=self.planar&(nz<.3);horizontal=self.planar&(nz>.92)
            rgb[vertical]=[81,164,237];rgb[horizontal]=[244,186,88]
            if z is not None:rgb[np.abs(a[:,2]-z)<.12]=[77,108,121]
            # Shading by surface orientation makes corners and face changes legible.
            light=np.array([.4,-.5,.77]);shade=.70+.30*np.abs(self.normals@light)
            rgb[self.planar]*=shade[self.planar,None]
        return rgb
    def mousePressEvent(self,e):
        if e.button() in (C.Qt.LeftButton,C.Qt.RightButton,C.Qt.MiddleButton):
            self.setFocus();self.drag=e.button();self.last_mouse=e.pos();e.accept()
    def mouseMoveEvent(self,e):
        if self.drag is None:return
        dx=e.x()-self.last_mouse.x();dy=e.y()-self.last_mouse.y();self.last_mouse=e.pos()
        if self.drag==C.Qt.LeftButton:
            self.yaw+=dx*.008;self.elevation=float(np.clip(self.elevation+dy*.008,-1.45,math.pi/2))
        else:self.pan+=np.array([dx,dy])
        self.update();e.accept()
    def mouseReleaseEvent(self,e):self.drag=None;e.accept()
    def wheelEvent(self,e):
        self.zoom=float(np.clip(self.zoom*math.exp(e.angleDelta().y()/120*.14),.15,15));self.update();e.accept()
    def mouseDoubleClickEvent(self,e):self.reset_view();e.accept()
    def raster(self):
        w,h=self.width(),self.height();rgba=np.zeros((h,w,4),dtype=np.uint8)
        keep=self.visible();a=self.xyz[keep]
        if not len(a):return rgba
        uv=np.rint(self.project(a)).astype(int);depth=((a-self.center)@self.basis().T)[:,2]
        rgb=self.colors()[keep]
        # Explicit z buffer: nearest point wins at every pixel, independent of input order.
        offsets=[(0,0)] if self.point_size==1 else [(0,0),(1,0),(0,1),(1,1)]
        if self.point_size>=3:offsets=[(x,y) for x in (-1,0,1) for y in (-1,0,1)]
        uv=np.concatenate([uv+[x,y] for x,y in offsets]);depth=np.tile(depth,len(offsets));rgb=np.tile(rgb,(len(offsets),1))
        on=(uv[:,0]>=0)&(uv[:,0]<w)&(uv[:,1]>=38)&(uv[:,1]<h-52)
        uv,depth,rgb=uv[on],depth[on],rgb[on]
        if not len(uv):return rgba
        pixels=uv[:,1]*w+uv[:,0];order=np.lexsort((-depth,pixels));_,first=np.unique(pixels[order],return_index=True);idx=order[first]
        shade=.70+.30*(depth[idx]-np.min(depth))/max(float(np.ptp(depth)),.01)
        rgba[uv[idx,1],uv[idx,0],:3]=np.clip(rgb[idx]*shade[:,None],0,255).astype(np.uint8)
        rgba[uv[idx,1],uv[idx,0],3]=255
        return rgba
    def paintEvent(self,event):
        p=G.QPainter(self);p.fillRect(self.rect(),G.QColor('#111c2c'))
        def point(v):return C.QPointF(float(v[0]),float(v[1]))
        def lines(vertices,color,width=1):
            a=self.project(vertices);p.setPen(G.QPen(G.QColor(color),width));p.drawPolyline(G.QPolygonF([point(v) for v in a]))
        if len(self.xyz):
            z=self.ground_z()
            if z is not None:
                cx,cy=self.center[:2];span=min(30,max(5,int(self.radius)));step=1 if span<=15 else 2
                for d in range(-span,span+1,step):
                    lines([[math.floor(cx)+d,cy-span,z],[math.floor(cx)+d,cy+span,z]],'#24364a')
                    lines([[cx-span,math.floor(cy)+d,z],[cx+span,math.floor(cy)+d,z]],'#24364a')
            rgba=self.raster();image=G.QImage(rgba.data,self.width(),self.height(),rgba.strides[0],G.QImage.Format_RGBA8888);p.drawImage(0,0,image)
            if len(self.path)>1:lines(self.path,'#ffbc68',2)
            origin=self.position if self.position is not None else [0,0,0]
            for axis,color in [(0,'#f27474'),(1,'#87d38e'),(2,'#78a8ff')]:
                end=np.array(origin,dtype=float);end[axis]+=.7;lines([origin,end],color,3)
            q=point(self.project([origin])[0]);p.setBrush(G.QColor('#ffb154'));p.setPen(C.Qt.NoPen);p.drawEllipse(q,5,5)
        else:
            p.setPen(G.QColor('#b3c5d9'));p.drawText(self.rect(),C.Qt.AlignCenter,'开始建图后显示三维点云\n保持静止，等待IMU初始化')
        p.fillRect(0,0,self.width(),38,G.QColor('#111c2c'));p.fillRect(0,self.height()-52,self.width(),52,G.QColor('#111c2c'))
        p.setPen(G.QColor('#b5c8df'))
        legend=('独立平面 %d 块 · 同一平面同色 / 不同平面异色 · 灰色为未归类点'%self.plane_count) if self.mode=='planes' else '灰青 地面候选   蓝 竖直面   黄 水平面   浅灰 其他点' if self.mode=='structure' else '相对高度：青 0m → 绿 1m → 黄 2m → 红 3m及以上'
        if self.mode=='planes' and self.plane_error:legend='平面提取未完成：'+self.plane_error[:72]
        p.drawText(14,24,legend)
        z=self.ground_z();status='地面未识别：高度裁切暂不生效，可手动指定地面Z' if z is None else '地面Z %.2fm（%s） · 网格1格%s米'%(z,'手动' if self.floor_override is not None else '估计',1 if self.radius<=15 else 2)
        p.drawText(14,self.height()-32,status+' · 仅调整显示，不改变保存地图')
        p.drawText(14,self.height()-11,'左键旋转 / 右键平移 / 滚轮缩放 · 平面分块为几何分割，不代表物体识别')
