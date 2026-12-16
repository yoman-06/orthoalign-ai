from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration as L, EnvironmentVariable,PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare

def generate_launch_description():
    opts=dict(port='/dev/ttyUSB0',use_yolo='true',rviz='true',dry_run='true',
              project_root=EnvironmentVariable('ORTHOALIGN_ROOT',default_value='.'),input_mode='auto')
    items=[DeclareLaunchArgument(k,default_value=v) for k,v in opts.items()]
    for name,extra in [('vision',['use_yolo','input_mode']),('tf',['input_mode']),('esp32_bridge',['port'])]:
        params={k:ParameterValue(L(k),value_type=bool if k in ('use_yolo','dry_run') else str)
                for k in ['project_root','dry_run']+extra}
        items.append(Node(package='orthoalign_ros2',executable='orthoalign_'+name+'_node',
                          parameters=[params],output='screen'))
    conf=PathJoinSubstitution([FindPackageShare('orthoalign_ros2'),'rviz','orthoalign.rviz'])
    items.append(Node(package='rviz2',executable='rviz2',arguments=['-d',conf],
                      condition=IfCondition(L('rviz')),output='screen'))
    return LaunchDescription(items)
