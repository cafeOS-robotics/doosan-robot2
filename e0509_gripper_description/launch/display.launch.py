"""View E0509 + RH-P12-RN(A) in RViz.

live:=false (default)  joint sliders, no hardware.
live:=true             follow the real robot: joint states come from /<namespace>/joint_states
                       (arm from the Doosan bringup, rh_r1 from e0509_gripper_driver when it
                       runs; joints with no source stay at 0). No sliders.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import Command, FindExecutable, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def _live_joint_states(context, description):
    ns = LaunchConfiguration('namespace').perform(context).strip('/')
    return [Node(package='joint_state_publisher', executable='joint_state_publisher',
                 parameters=[{'robot_description': description, 'rate': 30,
                              'source_list': [f'/{ns}/joint_states' if ns else '/joint_states']}])]


def generate_launch_description():
    pkg = FindPackageShare('e0509_gripper_description')
    args = [
        DeclareLaunchArgument('gripper_mount_yaw', default_value='-1.5707963'),
        DeclareLaunchArgument('gripper_tcp_xyz', default_value='0 0 0.11'),
        DeclareLaunchArgument('live', default_value='false'),
        DeclareLaunchArgument('wrist_camera', default_value='true'),
        DeclareLaunchArgument('camera_mount_yaw', default_value='-1.5707963'),
        # true only when the realsense2_camera driver is not running (it publishes these frames)
        DeclareLaunchArgument('camera_use_nominal_extrinsics', default_value='false'),
        DeclareLaunchArgument('namespace', default_value='dsr01'),
        # table (world) -> base_link "x y z roll pitch yaw"; empty = level, plate height
        DeclareLaunchArgument('world_to_base', default_value=''),
    ]
    description = ParameterValue(Command([
        PathJoinSubstitution([FindExecutable(name='xacro')]), ' ',
        PathJoinSubstitution([pkg, 'urdf', 'e0509_rh_p12_rn_a.urdf.xacro']),
        ' arm_control:=none gripper_control:=none',
        ' gripper_mount_yaw:=', LaunchConfiguration('gripper_mount_yaw'),
        ' gripper_tcp_xyz:="', LaunchConfiguration('gripper_tcp_xyz'), '"',
        ' wrist_camera:=', LaunchConfiguration('wrist_camera'),
        ' camera_mount_yaw:=', LaunchConfiguration('camera_mount_yaw'),
        ' camera_use_nominal_extrinsics:=', LaunchConfiguration('camera_use_nominal_extrinsics'),
        ' world_to_base:="', LaunchConfiguration('world_to_base'), '"',
    ]), value_type=str)

    return LaunchDescription(args + [
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': description}]),
        Node(package='joint_state_publisher_gui', executable='joint_state_publisher_gui',
             condition=UnlessCondition(LaunchConfiguration('live'))),
        OpaqueFunction(function=_live_joint_states,
                       kwargs={'description': description},
                       condition=IfCondition(LaunchConfiguration('live'))),
        Node(package='rviz2', executable='rviz2',
             arguments=['-d', PathJoinSubstitution([pkg, 'rviz', 'display.rviz'])]),
    ])
