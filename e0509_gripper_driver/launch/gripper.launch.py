"""Start the RH-P12-RN(A) driver.

  ros2 launch e0509_gripper_driver gripper.launch.py                    # real, needs dsr bringup
  ros2 launch e0509_gripper_driver gripper.launch.py transport:=sim     # no hardware
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    params = PathJoinSubstitution([FindPackageShare('e0509_gripper_driver'), 'config', 'gripper.yaml'])
    return LaunchDescription([
        DeclareLaunchArgument('namespace', default_value='dsr01'),
        DeclareLaunchArgument('transport', default_value='flange', description='flange | sim'),
        DeclareLaunchArgument('params_file', default_value=params),
        DeclareLaunchArgument('sim_object_position', default_value='-1',
                              description='sim only: pulse where an object blocks the fingers'),
        Node(
            package='e0509_gripper_driver', executable='gripper_driver', name='gripper_driver',
            namespace=LaunchConfiguration('namespace'), output='screen', emulate_tty=True,
            parameters=[LaunchConfiguration('params_file'), {
                'transport': LaunchConfiguration('transport'),
                'sim_object_position': LaunchConfiguration('sim_object_position'),
            }],
        ),
    ])
