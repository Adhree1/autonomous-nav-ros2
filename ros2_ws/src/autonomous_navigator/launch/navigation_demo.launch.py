from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_rviz = LaunchConfiguration('use_rviz')

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('turtlebot3_gazebo'), 'launch', 'turtlebot3_world.launch.py'])))

    return LaunchDescription([
        DeclareLaunchArgument('use_rviz', default_value='false'),
        gazebo,
        Node(package='autonomous_navigator', executable='navigator',
             output='screen', emulate_tty=True),
        Node(package='rviz2', executable='rviz2', condition=IfCondition(use_rviz)),
    ])
