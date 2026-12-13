import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node


def generate_launch_description():
    params = os.path.join(get_package_share_directory('orthoalign_core'), 'config', 'params.yaml')
    mode = LaunchConfiguration('mode')
    real = IfCondition(PythonExpression(["'", mode, "' == 'real'"]))
    sim = IfCondition(PythonExpression(["'", mode, "' == 'sim'"]))
    perception = LaunchConfiguration('perception')
    stub = IfCondition(PythonExpression(["'", perception, "' == 'stub'"]))
    pipeline = IfCondition(PythonExpression(["'", perception, "' == 'pipeline'"]))
    sim_time = {'use_sim_time': PythonExpression(["'", mode, "' == 'sim'"])}

    def node(exe, name, cond=None):
        return Node(package='orthoalign_core', executable=exe, name=name, parameters=[params, sim_time],
                    condition=cond, output='screen')

    return LaunchDescription([
        DeclareLaunchArgument('mode', default_value='real', description='real | sim'),
        DeclareLaunchArgument('perception', default_value='stub',
                              description='stub (valeurs fixes) | pipeline (M3/M3T reel)'),
        node('camera_node', 'cam_top', real),
        node('camera_node', 'cam_side', real),
        node('esp32_bridge_node', 'esp32_bridge_node', real),
        node('sim_bridge_node', 'sim_bridge_node', sim),
        node('perception_node', 'perception_node', stub),
        node('pipeline_node', 'pipeline_node', pipeline),
        node('alignment_node', 'alignment_node'),
        node('panel_node', 'panel_node'),
    ])
