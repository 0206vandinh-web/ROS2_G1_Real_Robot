from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import GroupAction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import SetRemap

def generate_launch_description():
    d=Path(__file__).resolve().parent
    p=Path(get_package_share_directory('slam_toolbox'))/'launch/online_async_launch.py'
    return LaunchDescription([GroupAction([
        SetRemap(src='/tf',dst='/g1_viz/tf'),
        SetRemap(src='/tf_static',dst='/g1_viz/tf_static'),
        SetRemap(src='/map',dst='/g1_viz/map'),
        SetRemap(src='/map_metadata',dst='/g1_viz/map_metadata'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(str(p)),launch_arguments={'slam_params_file':str(d/'mapping.yaml'),'use_sim_time':'false'}.items())
    ])])
