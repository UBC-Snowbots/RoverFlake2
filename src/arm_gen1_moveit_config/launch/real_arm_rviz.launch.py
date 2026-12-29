"""
Plan in RViz, execute on the REAL old stepper arm.

  RViz -> move_group -> arm_controller -> topic_based_ros2_control
       -> arm_velocity_translator -> stepper_arm_driver -> USB -> Teensy

arm_controller starts INACTIVE so nothing moves until you home the arm and turn it on:
  ros2 control switch_controllers --activate arm_controller

Usage:
  ros2 launch arm_gen1_moveit_config real_arm_rviz.launch.py                  # real arm
  ros2 launch arm_gen1_moveit_config real_arm_rviz.launch.py hardware:=unity  # SimFlake arm (needs rosbridge)
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder
from moveit_configs_utils.launches import (
    generate_move_group_launch,
    generate_moveit_rviz_launch,
    generate_rsp_launch,
    generate_static_virtual_joint_tfs_launch,
)


def generate_launch_description():
    hardware = LaunchConfiguration("hardware")
    is_real = PythonExpression(["'", hardware, "' == 'real'"])
    is_unity = PythonExpression(["'", hardware, "' == 'unity'"])

    moveit_config = (
        MoveItConfigsBuilder("dev_arm", package_name="arm_gen1_moveit_config")
        .robot_description(file_path="config/dev_arm_real.urdf.xacro")
        .to_moveit_configs()
    )

    controller_manager = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[str(moveit_config.package_path / "config/ros2_controllers_real.yaml")],
        remappings=[("/controller_manager/robot_description", "/robot_description")],
        output="screen",
    )

    joint_state_broadcaster_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster"],
    )

    arm_controller_spawner = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["arm_controller", "--inactive"],
    )

    stepper_arm_driver = Node(
        package="arm_hardware_interface",
        executable="stepper_arm_driver",
        output="screen",
        # The broadcaster owns /joint_states, so the driver's raw readings go here instead
        remappings=[("/joint_states", "/arm/joint_states")],
        condition=IfCondition(is_real),
    )

    translator = Node(
        package="arm_control",
        executable="arm_velocity_translator.py",
        output="screen",
        condition=IfCondition(is_real),
    )

    # The Unity arm turns the same way as RViz on every joint (needs motor_dirs all 1 in SimFlake ArmController.cs)
    translator_unity = Node(
        package="arm_control",
        executable="arm_velocity_translator.py",
        output="screen",
        parameters=[{"axis_dirs": [1, 1, 1, 1, 1, 1], "speed_scale": 1.0}],
        condition=IfCondition(is_unity),
    )

    # The table in the Unity ArmScene, so MoveIt plans around it
    unity_table = Node(
        package="arm_control",
        executable="unity_table.py",
        output="screen",
        condition=IfCondition(is_unity),
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("hardware", default_value="real", description="real or unity"),
            generate_static_virtual_joint_tfs_launch(moveit_config),
            generate_rsp_launch(moveit_config),
            generate_move_group_launch(moveit_config),
            generate_moveit_rviz_launch(moveit_config),
            controller_manager,
            joint_state_broadcaster_spawner,
            arm_controller_spawner,
            stepper_arm_driver,
            translator,
            translator_unity,
            unity_table,
        ]
    )
