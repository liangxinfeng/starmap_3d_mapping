"""Raw-input self-filter inspection, deliberately separate from saved maps."""
import time,math
import numpy as np
from PyQt5 import QtGui as G
from airy_view import MapView


class SelfFilterView(MapView):
    def __init__(self):
        super().__init__()
        self.labels=np.empty(0,dtype=bool);self.received=0.
        self.center=np.array([0.,0.,.8]);self.radius=1.8;self.clip_high=False
    def set_preview(self,xyz,removed):
        self.xyz=np.asarray(xyz);self.labels=np.asarray(removed,dtype=bool)
        self.normals=np.zeros_like(self.xyz);self.planar=np.zeros(len(self.xyz),dtype=bool)
        self.received=time.monotonic();self.update()
    def colors(self):
        rgb=np.tile([213.,220.,230.],(len(self.xyz),1))
        rgb[self.labels]=[42.,221.,212.]
        return rgb
    def paintEvent(self,event):
        super().paintEvent(event)
        p=G.QPainter(self);p.fillRect(0,0,self.width(),38,G.QColor('#111c2c'));p.setPen(G.QColor('#d5e6f7'))
        text='底盘坐标视角：灰白＝保留环境点   青色＝输入裁剪剔除点（不进入建图）'
        if time.monotonic()-self.received>1.:text='等待有效的输入过滤预览'
        p.drawText(12,25,text);p.end()
