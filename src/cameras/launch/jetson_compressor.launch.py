import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

DEFAULT_PARAMS = [
    {'image_raw.ffmpeg.encoder': 'hevc_nvmpi'},
    {'image_raw.ffmpeg.bit_rate': 300000},
    {'image_raw.ffmpeg.gop_size': 7},
    {'image_raw.ffmpeg.qmax': 30},
    {'image_raw.ffmpeg.encoder_av_options': 'num_capture_buffers:16,profile:main,preset:ultrafast'},
    {'qos_overrides./image_raw/ffmpeg.publisher.depth': 5},
    {'qos_overrides./image_raw/ffmpeg.publisher.reliability': 'reliable'},
]


def generate_launch_description():
    nodes = []

    cameras_config_path = os.path.join(
        get_package_share_directory('cameras'),
        'config', 'cameras.yaml'
    )
    with open(cameras_config_path, 'r') as f:
        cameras_config = yaml.safe_load(f)

    cameras = cameras_config.get('cameras', [])

    for camera in cameras:
        camera_name = camera['name']
        camera_params_file = camera['params_file']
        camera_params_path = os.path.join(
            get_package_share_directory('cameras'),
            'config', camera_params_file
        )
        camera_node = create_camera_node(camera_name, camera_params_path)
        nodes.append(camera_node)

    return LaunchDescription(nodes)

def create_camera_node(camera_name, camera_params):

    params = DEFAULT_PARAMS.copy()
    params.append(camera_params)

    return Node(
        package='v4l2_camera',
        executable='v4l2_camera_node',
        name=camera_name,
        output='screen',
        parameters=params,
        remappings=[
            ('/image_raw', f'/{camera_name}/image_raw'),
            ('/image_raw/ffmpeg', f'/{camera_name}/image_raw/ffmpeg'),
        ],
    )