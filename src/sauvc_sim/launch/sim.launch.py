"""Gazebo + bridge ROS 2 untuk arena virtual SAUVC 2027.

Contoh:
  ros2 launch sauvc_sim sim.launch.py                         # world uji (test_tank.sdf)
  ros2 launch sauvc_sim sim.launch.py world:=sauvc_arena.sdf  # world lain di share/sauvc_sim/worlds
  ros2 launch sauvc_sim sim.launch.py gui:=false              # tanpa jendela Gazebo (server saja)
  ros2 launch sauvc_sim sim.launch.py world:=sauvc_arena.sdf water_fx:=false  # air polos

water_fx (default true): air kolam realistis (riak, kaustik, ubin, kabut air) di world yang
memakai model://sauvc_water. Visual saja, fisika sama. Saat jalan: scripts/water_fx.sh on|off.

Setelah Gazebo jalan, jalankan ArduSub SITL (scripts/run_sitl.sh), lalu
bringup sauvc-27-win dengan fcu_url:=tcp://127.0.0.1:5762. Lihat README.md.
"""

import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (AppendEnvironmentVariable, DeclareLaunchArgument,
                            IncludeLaunchDescription, OpaqueFunction)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PKG = 'sauvc_sim'
WATER_PLAIN = '<uri>model://sauvc_water</uri>'
WATER_FX = '<uri>model://sauvc_water_fx</uri>'


def is_true(value):
    return value.strip().lower() in ('true', '1', 'yes', 'on')


def apply_water_fx(world, enable):
    """Pilih model air di world. Kalau perlu diubah, tulis salinan world ke /tmp."""
    with open(world) as fh:
        sdf = fh.read()
    want, other = (WATER_FX, WATER_PLAIN) if enable else (WATER_PLAIN, WATER_FX)
    if other not in sdf:
        if want not in sdf:
            print(f'[sim.launch] water_fx diabaikan: {os.path.basename(world)} '
                  'tidak memakai model://sauvc_water')
        return world
    name = os.path.splitext(os.path.basename(world))[0]
    out = os.path.join(tempfile.gettempdir(),
                       f'sauvc_{name}_{"fx" if enable else "plain"}_{os.getuid()}.sdf')
    with open(out, 'w') as fh:
        fh.write(sdf.replace(other, want))
    return out


def gazebo(context):
    share = get_package_share_directory(PKG)
    world = LaunchConfiguration('world').perform(context)
    if not os.path.isabs(world):
        world = os.path.join(share, 'worlds', world)
    world = apply_water_fx(world, is_true(LaunchConfiguration('water_fx').perform(context)))
    # -r: langsung jalan (ArduSub SITL menunggu frame pertama dari Gazebo)
    args = f'-r -v {LaunchConfiguration("verbose").perform(context)} {world}'
    if not is_true(LaunchConfiguration('gui').perform(context)):
        args = '-s ' + args
    return [IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': args, 'on_exit_shutdown': 'true'}.items(),
    )]


def generate_launch_description():
    share = get_package_share_directory(PKG)
    plugin_dir = os.environ.get('ARDUPILOT_GAZEBO_DIR',
                                os.path.expanduser('~/ardupilot_gazebo'))
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='test_tank.sdf',
                              description='Nama file di share/sauvc_sim/worlds, atau path absolut'),
        DeclareLaunchArgument('gui', default_value='true', description='Buka GUI Gazebo'),
        DeclareLaunchArgument('verbose', default_value='3', description='Level log Gazebo 0-4'),
        DeclareLaunchArgument('bridge', default_value='true', description='Jalankan ros_gz_bridge'),
        DeclareLaunchArgument('water_fx', default_value='true',
                              description='Air kolam realistis (true) atau polos (false). '
                                          'Saat jalan: scripts/water_fx.sh on|off'),

        # Model & plugin ArduPilot. (Env hook package juga menambah path models.)
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(share, 'models')),
        AppendEnvironmentVariable('GZ_SIM_SYSTEM_PLUGIN_PATH', os.path.join(plugin_dir, 'build')),

        OpaqueFunction(function=gazebo),

        Node(package='ros_gz_bridge', executable='parameter_bridge', name='gz_bridge',
             output='screen',
             parameters=[{'config_file': os.path.join(share, 'config', 'bridge.yaml'),
                          'use_sim_time': True}],
             condition=IfCondition(LaunchConfiguration('bridge'))),
    ])
