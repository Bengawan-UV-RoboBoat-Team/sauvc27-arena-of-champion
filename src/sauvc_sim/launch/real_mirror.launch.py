"""Jalankan MAVROS kedua (/real/mavros) + mirror perintah gerak dari simulasi ke real AUV.

Dipakai bersamaan dengan simulasi Gazebo + ArduSub SITL + (teleop atau bringup sim.launch.py):
  ros2 launch sauvc_sim real_mirror.launch.py
  ros2 launch sauvc_sim real_mirror.launch.py fcu_url:=serial:///dev/ttyACM0:115200 scale:=0.3
  ros2 launch sauvc_sim real_mirror.launch.py real_mode:=mirror   # ikuti mode SITL (hati-hati di darat)

PERINGATAN: Lepas baling-baling saat menguji thruster di darat.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def real_mavros_node(context):
    config = os.path.join(get_package_share_directory('sauvc_sim'), 'config', 'mavros_real.yaml')
    params = [config]
    overrides = {}
    for key in ('fcu_url', 'gcs_url'):
        value = LaunchConfiguration(key).perform(context).strip()
        if value:
            overrides[key] = value
    if overrides:
        params.append(overrides)

    return [Node(
        package='mavros',
        executable='mavros_node',
        namespace='real',
        output='screen',
        parameters=params,
        respawn=True,
        respawn_delay=2.0,
        condition=IfCondition(LaunchConfiguration('use_mavros')),
    )]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_mavros', default_value='true',
                              description='Jalankan MAVROS kedua di namespace /real'),
        DeclareLaunchArgument('fcu_url', default_value='serial:///dev/ttyACM0:115200',
                              description='URL Cube Orange asli (mis. serial:///dev/ttyACM0:115200)'),
        DeclareLaunchArgument('gcs_url', default_value='',
                              description='Opsional: teruskan MAVLink real AUV ke GCS'),
        DeclareLaunchArgument('real_mode', default_value='MANUAL',
                              description='Mode Cube asli: MANUAL (aman di darat), STABILIZE, ALT_HOLD, '
                                          'atau mirror (ikuti mode SITL)'),
        DeclareLaunchArgument('scale', default_value='1.0',
                              description='Skala kekuatan stick ke real AUV (0.0 .. 1.0)'),
        DeclareLaunchArgument('sync_arm', default_value='true',
                              description='true: otomatis arm/disarm Cube asli mengikuti SITL'),

        OpaqueFunction(function=real_mavros_node),

        Node(
            package='sauvc_sim',
            executable='real_auv_mirror.py',
            name='real_auv_mirror',
            output='screen',
            parameters=[{
                'sim_ns': '/mavros',
                'real_ns': '/real/mavros',
                'real_mode': LaunchConfiguration('real_mode'),
                'scale': ParameterValue(LaunchConfiguration('scale'), value_type=float),
                'sync_arm': ParameterValue(LaunchConfiguration('sync_arm'), value_type=bool),
            }],
        ),
    ])
