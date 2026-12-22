"""Read-only imports and runtime resolution. No sensor, V6, GUI or ROS node startup."""
import os,sys,subprocess,yaml
from pathlib import Path
assert os.environ['ATLAS_LIVE']=='0' and os.environ['ROS_DOMAIN_ID']=='174'
from runtime import APP,CONF,LIB,LOGDIR,ICON,ROOT,RPGO,INST,STATEDIR
from rpgo.msg import KeyFrame
import chassis,keyboard,cockpit,bridge,denoise,view
from device import HW
from rclpy.type_support import check_for_type_support
check_for_type_support(KeyFrame)
assert ICON.is_file() and ROOT.is_dir() and STATEDIR.is_dir() and LOGDIR.is_dir()
for module in (chassis,keyboard,cockpit,bridge,denoise,view):
    assert Path(module.__file__).parent==LIB
for f in (RPGO/'lib/rpgo/rpgo_backend_node', INST/'super_lio_slam/lib/super_lio_slam/super_lio_node'):
    assert os.access(f,os.X_OK)
    links=subprocess.check_output(['ldd',f],text=True)
    assert 'not found' not in links and '/ros2_ws/' not in links,links
    assert str(APP) in links
assert not any('/ros2_ws/' in f for f in sys.path)
assert yaml.safe_load((CONF/'backend.yaml').read_text())['loop_backend_node']['ros__parameters']['static_fusion']
assert yaml.safe_load((CONF/'airy.yaml').read_text())['/**']['ros__parameters']['lio.ros.lidar_topic']=='/cloud_atlas_airy/points'
assert HW['host']==os.uname().nodename and Path(HW['deployment']).is_file()
from atlas_fusion import worker,archive,fusion
import dufomap_bind,dufomap,pypatchworkpp
for module in (dufomap_bind,dufomap,pypatchworkpp):
    assert Path(module.__file__).is_relative_to(APP/'python')
cal=yaml.safe_load((CONF/'airy.yaml').read_text())['/**']['ros__parameters']['lio.extrinsic.lidar_imu']
assert len(cal)==12
fusion.Builder(cal[:3])
print('CLOUD_ATLAS_OK',APP.name,'ROS Jazzy, Airy, SuperLIO, RPGO, Qt, keyboard, direct watchdog imports only')





