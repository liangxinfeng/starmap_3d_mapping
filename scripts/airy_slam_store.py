"""Portable, versioned keyframe maps. No pickle or destructive directory reuse."""
import json,os,hashlib,uuid,shutil
from pathlib import Path
import numpy as np
from airy_slam_math import transform,voxel,descriptor
from airy_map_clean import final_map_mask,voxel_keys

def atomic_json(path,data):
    path=Path(path);temp=path.with_name(path.name+'.tmp')
    with temp.open('w',encoding='utf-8') as f:json.dump(data,f,ensure_ascii=False,indent=2,allow_nan=False);f.flush();os.fsync(f.fileno())
    os.replace(temp,path)

def sha(path):return hashlib.sha256(Path(path).read_bytes()).hexdigest()

def write_pcd(path,points):
    p=np.asarray(points,dtype='<f4').reshape(-1,3)
    with Path(path).open('wb') as f:
        f.write(('VERSION .7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\nWIDTH %d\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS %d\nDATA binary\n'%(len(p),len(p))).encode());f.write(p.tobytes());f.flush();os.fsync(f.fileno())

def map_cloud(frames,poses,limit=150000):
    batches=[];total=0
    for frame,t in zip(frames,poses):
        batches.append(transform(frame['points'],t));total+=len(frame['points'])
        if total>200000:
            batches=[voxel(np.concatenate(batches),.12,limit)];total=len(batches[0])
    return voxel(np.concatenate(batches),.12,limit) if batches else np.empty((0,3),np.float32)

def _matrix(value):
    t=np.asarray(value,dtype=float)
    if t.shape!=(4,4) or not np.isfinite(t).all() or not np.allclose(t[3],[0,0,0,1]) or not np.allclose(t[:3,:3].T@t[:3,:3],np.eye(3),atol=1e-4) or np.linalg.det(t[:3,:3])<.99:raise ValueError('地图位姿矩阵无效')
    return t

def prepare_final_map(frames,poses):
    cloud=map_cloud(frames,poses,2000000)
    keep,report=final_map_mask(cloud,poses)
    bad=np.unique(voxel_keys(cloud[~keep]))
    # Preserve any candidate voxels needed to keep a keyframe loadable.
    keys=[voxel_keys(transform(f['points'],t)) for f,t in zip(frames,poses)]
    protected=[]
    for k in keys:
        remove=np.isin(k,bad)
        if len(k)-int(remove.sum())<80:protected.append(k[remove])
    if protected:bad=np.setdiff1d(bad,np.unique(np.concatenate(protected)))
    cleaned=[];removed_samples=0
    for frame,k in zip(frames,keys):
        retain=~np.isin(k,bad);points=frame['points'][retain];removed_samples+=int((~retain).sum())
        cleaned.append(dict(frame,points=points,descriptor=descriptor(points) if not retain.all() else frame['descriptor']))
    result=map_cloud(cleaned,poses,2000000)
    report.update(after=len(result),removed=max(0,len(cloud)-len(result)),removed_keyframe_samples=removed_samples,
                  protected_small_keyframes=len(protected))
    return cleaned,result,report

def save_bundle(directory,frames,poses,edges,calibration,details,final_result=None):
    if not frames:raise ValueError('尚无关键帧，不能保存')
    frames,cloud,report=prepare_final_map(frames,poses)
    details=dict(details,final_denoise=report)
    parent=Path(directory).resolve();parent.mkdir(parents=True,exist_ok=True)
    name='map_'+uuid.uuid4().hex[:12];stage=parent/('.'+name+'.partial');target=parent/name
    stage.mkdir();(stage/'keyframes').mkdir()
    entries=[]
    # Staging is only published by one atomic rename after every file succeeds.
    for i,(frame,t) in enumerate(zip(frames,poses)):
        filename='keyframes/%06d.npz'%i;dest=stage/filename
        np.savez_compressed(dest,points=frame['points'].astype(np.float32),raw_pose=frame['raw'],imu_to_level=frame['level'],descriptor=frame['descriptor'])
        entries.append(dict(file=filename,sha256=sha(dest),stamp=frame['stamp'],pose=t.tolist()))
    write_pcd(stage/'optimized.pcd',cloud)
    metadata=dict(format='airy-keyframes-v1',map_id=name,frame='airy_global',robot=345,keyframes=entries,
                  edges=[dict(e,measurement=e['measurement'].tolist()) for e in edges],calibration=calibration,details=details,
                  cloud='optimized.pcd',cloud_sha256=sha(stage/'optimized.pcd'),point_count=len(cloud))
    atomic_json(stage/'manifest.json',metadata);stage.rename(target)
    if final_result is not None:final_result.update(cloud=cloud,report=report)
    return target/'manifest.json'

def load_bundle(path):
    path=Path(path).expanduser().resolve()
    if path.is_dir():path=path/'manifest.json'
    if path.stat().st_size>8000000:raise ValueError('地图清单超过大小限制')
    data=json.loads(path.read_text())
    if data.get('format')!='airy-keyframes-v1':raise ValueError('请选择完整关键帧地图manifest.json；普通PCD没有重定位索引')
    entries=data.get('keyframes',[])
    if not 1<=len(entries)<=800:raise ValueError('关键帧数量无效或超出800帧限制')
    frames=[];poses=[]
    for e in entries:
        p=(path.parent/e['file']).resolve()
        if not p.is_relative_to(path.parent) or p.suffix!='.npz' or p.stat().st_size>4000000:raise ValueError('关键帧文件路径或大小异常')
        if sha(p)!=e['sha256']:raise ValueError('关键帧校验失败：'+p.name)
        with np.load(p,allow_pickle=False) as a:
            points=np.array(a['points']);desc=np.array(a['descriptor'])
            if points.ndim!=2 or points.shape[1]!=3 or not 80<=len(points)<=12000 or not np.isfinite(points).all():raise ValueError('关键帧点云无效')
            if desc.shape!=(20,60) or not np.isfinite(desc).all():raise ValueError('描述子无效')
            frames.append(dict(points=points,raw=_matrix(a['raw_pose']),level=_matrix(a['imu_to_level']),descriptor=desc,stamp=float(e['stamp'])))
        poses.append(_matrix(e['pose']))
    edges=[]
    for e in data.get('edges',[]):
        if not 0<=e['i']<len(frames) or not 0<=e['j']<len(frames):raise ValueError('图约束索引异常')
        edges.append(dict(e,measurement=_matrix(e['measurement'])))
    return frames,poses,edges,data,path
