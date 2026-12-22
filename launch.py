#!/usr/bin/python3 -IB
"""Local test launcher. Reuse platform locks, hardware bindings and map paths."""
from pathlib import Path
import os,subprocess,sys,hashlib
BASE=Path('/home/ubuntu/robot_platform')
APP=Path(__file__).resolve().parent
sys.path[:0]=[str(BASE/'platform/manager'),str(BASE/'platform/adapters')]
from base import lock_app,lock,current,validate_release,require
import socket
from base import R, H, read, digest

def environment(live=False):
    rel=current()
    validate_release(rel)
    # The standalone test build owns its binaries but shares platform locks, device guards and map storage.
    require(BASE==R==H/'robot_platform' and APP==H/'robot_workspace/people/liangxinfeng/cloud_atlas','测试包设备路径不匹配')
    d=dict(ATLAS_CONFIG=R/'config/modules'/'cloud_atlas',LIO_HOME=R/'data'/'cloud_atlas',
           ATLAS_STATE=R/'runtime/state'/'cloud_atlas',ATLAS_LOGS=R/'runtime/logs'/'cloud_atlas',
           XDG_CACHE_HOME=R/'runtime/cache'/'cloud_atlas')
    for f in d.values():
        require(f.resolve()==f and f.is_dir(),'云图目录缺失或重定向 '+str(f))
    require((d['LIO_HOME']/'maps').resolve()==d['LIO_HOME']/'maps' and (d['LIO_HOME']/'maps').is_dir(),'地图目录无效')
    cfg=d['ATLAS_CONFIG']
    hw=read(cfg/'hardware.json')
    profile=read(R/'config/robot.yaml')
    require(hw['robot_id']==str(profile['robot_id'])==str(read(R/'config/platform.yaml')['robot_id'])=='352'
        and hw['host']==socket.gethostname()=='autolife-robot-352' and hw['domain']==72,'云图设备配置未验证')
    require(all((cfg/f).resolve()==cfg/f and (cfg/f).is_file() for f in ['hardware.json','airy.yaml','backend.yaml','cyclone.xml','factory_calibration.json']),'云图配置或标定不完整')
    require(digest(cfg/'hardware.json')=='2f5fe2e66f64762c6acb4a24818b6b25a8d909713043690fe5ddcae4d2093a36','云图本机设备绑定已改变，需重新验证')
    require((APP/'bin/run').is_file() and os.access(APP/'bin/run',os.X_OK),'云图运行入口不可用')
    env=dict(os.environ,**{k:str(v) for k,v in d.items()},ATLAS_LIVE='1' if live else '0')
    require(APP.resolve()==APP and APP.is_dir(),'测试包路径已更改')
    for line in (APP/'test-files.sha256').read_text().splitlines():
        expected,name=line.split('  ',1)
        path=APP/name
        require(path.resolve()==path and path.is_file() and hashlib.sha256(path.read_bytes()).hexdigest()==expected,'测试包校验失败 '+name)
    return env

def run(test=False):
    with lock_app('cloud_atlas'):
        with lock('platform'):
            env=environment(not test)
        cmd=str(APP/'bin/run')
        subprocess.run([cmd,'check'],env=env,check=True,timeout=35)
        if test:
            print('TEST_LAUNCHER_OK',flush=True)
            return
        require(os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY'),'请从本机图形桌面启动测试版')
        subprocess.run([cmd,'live'],env=env,check=True)

if __name__=='__main__':
    try:
        os.umask(0o077)
        os.chdir(BASE)
        require(sys.argv[1:] in ([],['--check']),'未知参数')
        run(bool(sys.argv[1:]))
    except Exception as exc:
        print(str(exc),file=sys.stderr,flush=True)
        if len(sys.argv)==1:
            subprocess.run(['zenity','--error','--no-markup','--title=云图 · 测试','--text='+str(exc)[:220]])
        sys.exit(1)

