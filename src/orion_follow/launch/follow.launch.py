"""Start the Follow! glue: perception_node, tracker_node, mission_node and (optionally) the camera mount TF.

    ros2 launch orion_follow follow.launch.py [image_topic:=/realsense415/image_raw_decoded] [use_mount_tf:=true] [device:=cpu]

Each node loads config/<name>.yaml from the package share directory when that file exists. perception_node needs
`orion_bench` importable and the Orion models findable (ORION_HOME, ORION_MODELS_DIR): see README.md section 6.

With use_mount_tf:=true this file publishes base_link -> camera_link -> camera_color_frame ->
camera_color_optical_frame with static_transform_publisher, using the `mount` section of config/tracker.yaml
(`tracker_node.ros__parameters.mount`). The numbers there are a guess until the real mount is measured
(CAMERA_MOUNT.md in UBC-Snowbots/LearnFlake2 orion/docs). Use `use_mount_tf:=false` when something else already publishes those frames
(for example a realsense2_camera node or the rover URDF).
"""
import math
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import yaml

# Used only when config/tracker.yaml has no `mount` section. Same numbers as the draft in tracker.yaml.
DEFAULT_MOUNT = {"parent_frame": "base_link", "x": 0.20, "y": 0.0, "z": 0.14, "roll_deg": 0.0,
                 "pitch_down_deg": 0.0, "yaw_left_deg": 0.0, "color_offset_y": 0.015}


def read_mount(tracker_yaml):
    """Mount parameters from tracker.yaml (nested under tracker_node.ros__parameters.mount) over DEFAULT_MOUNT."""
    mount = dict(DEFAULT_MOUNT)
    if os.path.isfile(tracker_yaml):
        with open(tracker_yaml, encoding="utf-8") as stream:
            document = yaml.safe_load(stream) or {}
        mount.update(document.get("tracker_node", {}).get("ros__parameters", {}).get("mount", {}))
    return mount


def transform(name, parent, child, x=0.0, y=0.0, z=0.0, roll=0.0, pitch=0.0, yaw=0.0):
    """static_transform_publisher (Jazzy flag syntax); angles in radians, parent -> child."""
    values = {"x": x, "y": y, "z": z, "roll": roll, "pitch": pitch, "yaw": yaw}
    arguments = [item for key, value in values.items() for item in (f"--{key}", repr(float(value)))]
    arguments += ["--frame-id", parent, "--child-frame-id", child]
    return Node(package="tf2_ros", executable="static_transform_publisher", name=name, arguments=arguments)


def mount_transforms(mount):
    """base_link -> camera_link (the mount), -> camera_color_frame (colour imager), -> optical frame."""
    return [
        transform("orion_camera_mount", mount["parent_frame"], "camera_link", mount["x"], mount["y"], mount["z"],
                  math.radians(mount["roll_deg"]), math.radians(mount["pitch_down_deg"]), math.radians(mount["yaw_left_deg"])),
        transform("orion_camera_color", "camera_link", "camera_color_frame", y=mount["color_offset_y"]),
        transform("orion_camera_optical", "camera_color_frame", "camera_color_optical_frame", roll=-math.pi / 2, yaw=-math.pi / 2),
    ]


def launch_setup(context):
    share = get_package_share_directory("orion_follow")
    actions = []
    if LaunchConfiguration("use_mount_tf").perform(context).lower() in ("true", "1", "yes"):
        mount = read_mount(os.path.join(share, "config", "tracker.yaml"))
        actions.append(LogInfo(msg=f"Publishing the draft camera mount {mount['parent_frame']} -> camera_link: "
                                   + ", ".join(f"{key}={value}" for key, value in mount.items() if key != "parent_frame")))
        actions += mount_transforms(mount)

    def config(name):
        path = os.path.join(share, "config", f"{name}.yaml")
        return [path] if os.path.isfile(path) else []

    actions.append(Node(package="orion_follow", executable="perception_node", name="perception_node", output="screen",
                        parameters=config("perception") + [{"image_topic": LaunchConfiguration("image_topic"),
                                                            "device": LaunchConfiguration("device")}]))
    actions.append(Node(package="orion_follow", executable="tracker_node", name="tracker_node", output="screen",
                        parameters=config("tracker")))
    actions.append(Node(package="orion_follow", executable="mission_node", name="mission_node", output="screen",
                        parameters=config("mission")))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("image_topic", default_value="/realsense415/image_raw_decoded",
                              description="Front camera colour image (RealSense D415 via cameras_cpp)"),
        DeclareLaunchArgument("use_mount_tf", default_value="true",
                              description="Publish base_link -> camera_link and the colour frames from the draft mount"),
        DeclareLaunchArgument("device", default_value="cpu", description="cpu or cuda, for Orion's models"),
        OpaqueFunction(function=launch_setup),
    ])
