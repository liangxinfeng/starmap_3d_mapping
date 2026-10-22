"""One bounded base-fixed sector, independent of joints and gripper templates.

Every return inside this volume is removed, including external objects. This
is not semantic self recognition. No automatic growth or learned exceptions.
"""
import hashlib,json,time
from pathlib import Path
import numpy as np

class FixedSectorFilter:
    def __init__(self,config):
        d=json.loads(Path(config).read_text()) if isinstance(config,(str,Path)) else dict(config)
        keys={'origin_x','origin_y','radius','half_angle_deg','z_min','z_max'}
        if set(d)!=keys:raise ValueError('固定扇形配置字段不完整')
        d={k:float(d[k]) for k in sorted(keys)}
        if not np.isfinite(list(d.values())).all():raise ValueError('固定扇形配置含非有限值')
        if not (-.12<=d['origin_x']<=0 and abs(d['origin_y'])<=.02 and .3<=d['radius']<=.8 and 90<=d['half_angle_deg']<=140 and .3<=d['z_min']<d['z_max']<=2.1):
            raise ValueError('固定扇形超出设计边界')
        self.config=d;self.digest=hashlib.sha256(('fixed-sector-v2-core22:'+json.dumps(d,sort_keys=True,separators=(',',':'))).encode()).hexdigest()
        self.last_body=np.empty((0,3));self.last_mask=np.empty(0,bool)
        self.stats=dict(filter_mode='fixed_sector_volume',sector_config=d,sector_hash=self.digest,filter_ms=0.,sector_removed=0)
    def mask(self,points,*unused):
        start=time.perf_counter();p=np.asarray(points,dtype=float)
        if p.ndim!=2 or p.shape[1]!=3 or not np.isfinite(p).all():raise ValueError('固定扇形点云无效')
        d=self.config;xy=p[:,:2]-[d['origin_x'],d['origin_y']]
        inside=(np.sum(xy*xy,axis=1)<=d['radius']**2+1e-12)&(np.abs(np.arctan2(xy[:,1],xy[:,0]))<=np.radians(d['half_angle_deg'])+1e-12)&(p[:,2]>=d['z_min']-1e-12)&(p[:,2]<=d['z_max']+1e-12)
        # Fixed chassis INTERIOR only: radius 22 cm about x=2 cm lies within
        # the factory footprint (x -30..34 cm, y +-25 cm). No obstacle margin
        # is included here. This covers top-cover returns below the upper sector.
        core=(np.sum((p[:,:2]-[.02,0.])**2,axis=1)<=.22**2+1e-12)&(p[:,2]>=.08-1e-12)&(p[:,2]<=.35+1e-12)
        inside|=core
        self.last_body=p;self.last_mask=inside
        self.stats.update(filter_ms=(time.perf_counter()-start)*1000,sector_removed=int(inside.sum()))
        return inside
    def wireframe(self):
        d=self.config;a=np.linspace(-np.radians(d['half_angle_deg']),np.radians(d['half_angle_deg']),65)
        xy=np.column_stack([d['origin_x']+d['radius']*np.cos(a),d['origin_y']+d['radius']*np.sin(a)])
        rings=[np.column_stack([xy,np.full(len(a),z)]) for z in [d['z_min'],d['z_max']]]
        lines=rings.copy()
        for z,ring in zip([d['z_min'],d['z_max']],rings):
            for i in [0,-1]:lines.append(np.array([[d['origin_x'],d['origin_y'],z],ring[i]]))
        for x,y in [[d['origin_x'],d['origin_y']],xy[0],xy[-1]]:lines.append(np.array([[x,y,d['z_min']],[x,y,d['z_max']]]))
        a=np.linspace(0,2*np.pi,65);circle=np.column_stack([.02+.22*np.cos(a),.22*np.sin(a)])
        for z in [.08,.35]:lines.append(np.column_stack([circle,np.full(len(a),z)]))
        return lines
