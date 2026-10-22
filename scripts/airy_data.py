"""AIRY data validation without ROS, hardware writes or guessed timestamps."""
import numpy as np
WIRE_DTYPE=np.dtype({'names':['x','y','z','intensity','ring','timestamp'],
                    'formats':['<f4','<f4','<f4','<f4','<u2','<f8'],
                    'offsets':[0,4,8,12,16,20],'itemsize':28})
def prepare_cloud(points, now, rotation, translation, box_min=None, box_max=None, self_filter=None,timed_self_filter=None):
    required={'x','y','z','intensity','ring','timestamp'}
    if not required.issubset(points.dtype.names or ()):
        raise ValueError('原始点云缺少逐点时间/线号；禁止使用XYZ简化点云')
    if not 100 <= len(points) <= 200000:raise ValueError('原始点数异常')
    xyz=np.column_stack([points[k] for k in ('x','y','z')])
    valid=np.isfinite(xyz).all(axis=1)&np.isfinite(points['timestamp'])&(points['ring']<96)
    if np.count_nonzero(valid)<100:raise ValueError('有效点不足')
    times=points['timestamp'][valid];start=float(times.min());end=float(times.max())
    if not .06 <= end-start <= .15:raise ValueError('逐点时间跨度异常')
    if not -.05 <= now-end <= .5:raise ValueError('点云过期或时钟不同步')
    body=xyz@rotation.T+translation
    if self_filter is not None or timed_self_filter is not None:
        if self_filter is not None and timed_self_filter is not None:raise ValueError('不能同时使用两种自体过滤回调')
        inside=np.zeros(len(points),dtype=bool)
        result=np.asarray(timed_self_filter(body[valid],points['timestamp'][valid]) if timed_self_filter is not None else self_filter(body[valid],start,end))
        if result.dtype!=np.bool_ or result.shape!=(int(valid.sum()),):
            raise ValueError('自体过滤结果格式无效')
        inside[valid]=result
    else:
        # Legacy helper contract only. Production bridge always supplies the
        # timestamp-checked mesh/template filter; no runtime box fallback.
        if box_min is None or box_max is None:raise ValueError('缺少自体过滤器')
        inside=np.all((body>=box_min)&(body<=box_max),axis=1)
    distance2=np.sum(xyz*xyz,axis=1)
    valid &= ~inside & (distance2>.15**2) & (distance2<40**2)
    selected=points[valid]
    if len(selected)<100:raise ValueError('机身过滤后有效点不足')
    selected=selected[np.argsort(selected['timestamp'],kind='stable')]
    wire=np.zeros(len(selected),dtype=WIRE_DTYPE)
    for name in wire.dtype.names:wire[name]=selected[name]
    return wire,start,end,int(np.count_nonzero(inside))
