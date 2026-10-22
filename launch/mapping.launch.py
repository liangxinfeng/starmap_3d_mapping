import os,uuid
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument,RegisterEventHandler,EmitEvent
from launch.events import Shutdown
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory

def generate_launch_description():
    share=get_package_share_directory('starmap_3d_mapping')
    output=LaunchConfiguration('output_dir')
    core=Node(package='starmap_3d_mapping',executable='airy_mapping',name='mapping',namespace='airy_fast_lio',output='screen',
              parameters=[os.path.join(share,'config','airy345.yaml'),{'map_file_path':output,'publish.scan_bodyframe_pub_en':True,'publish.map_en':False}],
              additional_env={'OMP_NUM_THREADS':'2','OPENBLAS_NUM_THREADS':'1'})
    bridge=Node(package='starmap_3d_mapping',executable='airy_bridge.py',namespace='airy_fast_lio',output='screen',
                parameters=[{'dynamic_self_filter':ParameterValue(LaunchConfiguration('dynamic_self_filter'),value_type=bool),'fixed_sector_filter':ParameterValue(LaunchConfiguration('fixed_sector_filter'),value_type=bool)}],
                additional_env={'OPENBLAS_NUM_THREADS':'1','OMP_NUM_THREADS':'1',
                    'PYTHONPATH':'/home/ubuntu/miniconda3/envs/robot_env/lib/python3.12/site-packages:'+os.environ.get('PYTHONPATH','')})
    backend=Node(package='starmap_3d_mapping',executable='airy_backend.py',namespace='airy_fast_lio',output='screen',
                 parameters=[{'output_dir':output,'save_dir':LaunchConfiguration('save_dir'),'mode':LaunchConfiguration('mode'),'map_path':ParameterValue(LaunchConfiguration('map_path'),value_type=str),
                              'localization_algorithm':LaunchConfiguration('localization_algorithm'),
                              'loop_enabled':ParameterValue(LaunchConfiguration('loop_enabled'),value_type=bool)}],
                 additional_env={'OPENBLAS_NUM_THREADS':'1','OMP_NUM_THREADS':'1'})
    return LaunchDescription([
        DeclareLaunchArgument('output_dir',default_value=os.path.expanduser('~/.cache/airy_fast_lio_mapping/'+uuid.uuid4().hex)),
        DeclareLaunchArgument('save_dir',default_value=os.path.expanduser('~/ros2_ws/maps/airy_3d')),
        DeclareLaunchArgument('mode',default_value='mapping'),DeclareLaunchArgument('map_path',default_value=''),
        DeclareLaunchArgument('dynamic_self_filter',default_value='false'),
        DeclareLaunchArgument('fixed_sector_filter',default_value='true'),
        DeclareLaunchArgument('loop_enabled',default_value='true'),
        DeclareLaunchArgument('localization_algorithm',default_value='context_localization',choices=['context_localization','plane_localization']),
        RegisterEventHandler(OnProcessExit(target_action=bridge,on_exit=[EmitEvent(event=Shutdown(reason='AIRY bridge stopped'))])),
        RegisterEventHandler(OnProcessExit(target_action=core,on_exit=[EmitEvent(event=Shutdown(reason='FAST-LIO2 stopped'))])),
        RegisterEventHandler(OnProcessExit(target_action=backend,on_exit=[EmitEvent(event=Shutdown(reason='3D backend stopped'))])),
        core,bridge,backend])
