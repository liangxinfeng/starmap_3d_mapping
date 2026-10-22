"""Light keyframe-only isolated-point rejection, never a navigation freespace mask."""
import numpy as np
from scipy.spatial import cKDTree

def supported_neighbours(points,radius):
    distances,indices=cKDTree(points).query(points,k=3,workers=1)
    core=distances[:,2]<=radius
    # Keep a thin structure's endpoint when its nearest neighbour has
    # sufficient support. Isolated singles/pairs have no supported core.
    return core|((distances[:,1]<=radius)&core[indices[:,1]])

def clean_keyframe(points):
    p=np.asarray(points)
    if len(p)<150:return p,dict(noise_removed=0,noise_note='点数不足，未去噪')
    radius=np.clip(.32+.012*np.linalg.norm(p,axis=1),.32,.70)
    keep=supported_neighbours(p,radius)
    removed=int((~keep).sum())
    if removed>len(p)*.15 or keep.sum()<150:
        return p,dict(noise_removed=0,noise_candidates=removed,noise_note='场景较稀疏，保留原点以免误删')
    return p[keep],dict(noise_removed=removed,noise_candidates=removed,noise_note='关键帧孤立点去噪')

def final_map_mask(cloud,poses):
    """Merged-map isolated points: need two other neighbours.

    Radius adapts to distance from the nearest observed robot position, rather
    than distance from map origin. If >5% would be removed, keep the map and
    report sparse geometry instead of silently erasing it.
    """
    p=np.asarray(cloud);keep=np.ones(len(p),bool)
    info=dict(method='merged_map_radius_v1',before=len(p),after=len(p),removed=0,applied=False)
    if len(p)<150:return keep,dict(info,note='地图较小，保留原点')
    origins=np.array([t[:3,3] for t in poses])
    distance,_=cKDTree(origins).query(p,workers=1)
    radius=np.clip(.28+.012*distance,.28,.65)
    candidate=supported_neighbours(p,radius);removed=int((~candidate).sum())
    if removed>len(p)*.05:return keep,dict(info,candidates=removed,note='候选超过5%，保留稀疏结构')
    return candidate,dict(info,after=int(candidate.sum()),removed=removed,applied=True,note='合并地图孤立点清理')

def voxel_keys(points,size=.12):
    a=np.ascontiguousarray(np.floor(np.asarray(points)/size).astype(np.int64))
    return a.view(np.dtype([('x','<i8'),('y','<i8'),('z','<i8')])).reshape(-1)
