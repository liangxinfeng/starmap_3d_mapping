import numpy as np
from scipy.spatial.transform import Rotation,Slerp

def world_poses(records,anchors):
    stamps=np.array([r[0] for r in records])
    ts=np.array([a[0] for a in anchors])
    if not len(records) or not len(ts) or not np.isfinite(stamps).all() or not np.isfinite(ts).all():
        raise ValueError('没有有效的观测或位姿锚点')
    if np.any(np.diff(stamps)<=0) or np.any(np.diff(ts)<=0):
        raise ValueError('时间戳非递增')
    # Corrections transform the raw SuperLIO frame to the optimized map.
    # Interpolate corrections, not local robot motion. Anchor poses remain exact.
    corr=np.stack([pose@np.linalg.inv(raw) for _,raw,pose in anchors])
    timeline=np.clip(stamps,ts[0],ts[-1])
    transforms=np.repeat(corr[:1],len(records),axis=0)
    if len(ts)>1:
        transforms[:,:3,:3]=Slerp(ts,Rotation.from_matrix(corr[:,:3,:3]))(timeline).as_matrix()
        for i in range(3):
            transforms[:,i,3]=np.interp(timeline,ts,corr[:,i,3])
    poses=transforms@np.stack([r[1] for r in records])
    if not np.isfinite(poses).all():raise ValueError('位姿无效')
    return poses


