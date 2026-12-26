"""View E0509 + RH-P12-RN(A) in RViz with joint sliders (no hardware)."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    pkg = FindPackageShare('e0509_gripper_description')
    args = [
        DeclareLaunchArgument('gripper_mount_xyz', default_value='0 0 0'),
        DeclareLaunchArgument('gripper_mount_rpy', default_value='0 0 0'),
        DeclareLaunchArgument('gripper_tcp_xyz', default_value='0 0 0.11'),
    ]
    description = ParameterValue(Command([
        PathJoinSubstitution([FindExecutable(name='xacro')]), ' ',
        PathJoinSubstitution([pkg, 'urdf', 'e0509_rh_p12_rn_a.urdf.xacro']),
        ' arm_control:=none gripper_control:=none',
        ' gripper_mount_xyz:="', LaunchConfiguration('gripper_mount_xyz'), '"',
        ' gripper_mount_rpy:="', LaunchConfiguration('gripper_mount_rpy'), '"',
        ' gripper_tcp_xyz:="', LaunchConfiguration('gripper_tcp_xyz'), '"',
    ]), value_type=str)

    return LaunchDescription(args + [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': description}]),
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui'),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', PathJoinSubstitution([pkg, 'rviz', 'display.rviz'])]),
    ])
