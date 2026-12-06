from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'drive_mapping',
            default_value='PS4_DRIVE',
            choices=['PS4_DRIVE', 'PS4_JOY_LINUX', 'PS4_JOY_LINUX_ANDRES',
                     'SWITCH_PRO_CONTROLLER', 'CYBORG_JOYSTICK'],
            description='Controller mapping for the drive node; must match the /joy device and driver.'
        ),
        Node(
            package='joy_linux',
            executable='joy_linux_node',
            name='joy_linux_node',
            output='screen'
        ),
	Node(
		package='drive_control',
		executable='drive_control_node',
		name='drive_control_node',
		parameters=[{'drive_mapping': LaunchConfiguration('drive_mapping')}],
		output='screen'
	),
	Node(
		package='drive_control',
		executable='motor_control_node',
		name='motor_control_node',
		output='screen'
	),
	Node(
		package='drive_control',
		executable='wheel_speed_node',
		name='wheel_speed_node',
		output='screen'
	)
    ])
