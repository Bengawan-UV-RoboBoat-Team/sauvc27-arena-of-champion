"""Gazebo + bridge ROS 2 untuk arena virtual SAUVC 2027.

Contoh:
  ros2 launch sauvc_sim sim.launch.py                         # world uji (test_tank.sdf)
  ros2 launch sauvc_sim sim.launch.py world:=sauvc_arena.sdf  # world lain di share/sauvc_sim/worlds
  ros2 launch sauvc_sim sim.launch.py gui:=false              # tanpa jendela Gazebo (server saja)
  ros2 launch sauvc_sim sim.launch.py world:=sauvc_arena.sdf water_fx:=false  # air polos

  ros2 launch sauvc_sim sim.launch.py world:=sauvc_arena.sdf orange_flare_seed:=42    # posisi acak bisa diulang
  ros2 launch sauvc_sim sim.launch.py world:=sauvc_arena.sdf orange_flare:=30,-6     # posisi tetap x,y
  ros2 launch sauvc_sim sim.launch.py world:=sauvc_arena.sdf orange_flare:=world     # pakai pose di file world
  ros2 launch sauvc_sim sim.launch.py world:=sauvc_arena.sdf nav_gate:=30            # gate navigasi di x = 30
  ros2 launch sauvc_sim sim.launch.py world:=sauvc_arena.sdf nav_gate_seed:=5        # posisi gate acak yang sama lagi

water_fx (default true): air kolam realistis (riak, kaustik, ubin, kabut air) di world yang
memakai model://sauvc_water. Visual saja, fisika sama. Saat jalan: scripts/water_fx.sh on|off.

orange_flare / nav_gate (default random): posisi prop arena di world yang punya include bernama
sama. random = acak dalam zona rulebook (RANDOM_PROPS), seed dicetak di log supaya bisa diulang
dengan <prop>_seed. world = pakai pose di file world. Atau isi posisi manual: x,y (orange_flare)
atau x (nav_gate, y tetap di garis gate). z otomatis = tinggi lantai di posisi x.

Setelah Gazebo jalan, jalankan ArduSub SITL (scripts/run_sitl.sh), lalu
bringup sauvc-27-win dengan fcu_url:=tcp://127.0.0.1:5762. Lihat README.md.
"""

import importlib.util
import math
import os
import random
import re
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

# Prop arena yang posisinya diacak tiap launch (frame world, lihat worlds/sauvc_arena.sdf).
# Kunci = <name> include di world = nama argumen launch. x/y = rentang acak (sama = tetap).
# yaw None = acak (bentuk tidak simetris, mis. pemberat flare), angka = tetap.
RANDOM_PROPS = {
    # Rulebook 9.1 / Figure 5: zona 4-8 m dari dinding sisi starting zone (y = -12.5), x dari
    # batas qualification arena (10) sampai dinding kanan (50). Margin 0.5 m dari gate
    # qualification (x = 10) dan dinding.
    'orange_flare': {'x': (10.5, 49.5), 'y': (-8.5, -4.5), 'yaw': None},
    # Rulebook 9.1 / Figure 5: garis ~12 m dari dinding sisi starting zone (y = -0.5), sepanjang
    # main arena 28 m dari dinding kanan (x = 22 .. 50). Margin 1 m untuk kotak dasar gate.
    # yaw +90 derajat: AUV lewat searah +y, tiang merah di -x.
    'nav_gate': {'x': (23.0, 49.0), 'y': (-0.5, -0.5), 'yaw': 1.5708},
}


def is_true(value):
    return value.strip().lower() in ('true', '1', 'yes', 'on')


def apply_water_fx(sdf, name, enable):
    """Pilih model air di world."""
    want, other = (WATER_FX, WATER_PLAIN) if enable else (WATER_PLAIN, WATER_FX)
    if other not in sdf:
        if want not in sdf:
            print(f'[sim.launch] water_fx diabaikan: {name} tidak memakai model://sauvc_water')
        return sdf
    return sdf.replace(other, want)


def floor_z_func(share):
    """floor_z() dari tools/generate_pool.py: sumber tunggal profil lantai kolam."""
    spec = importlib.util.spec_from_file_location(
        'generate_pool', os.path.join(share, 'tools', 'generate_pool.py'))
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.floor_z


def place_prop(sdf, world_name, prop, mode, seed, floor_z):
    """Atur pose prop: random (dalam zona RANDOM_PROPS), world (biarkan), atau posisi manual."""
    pattern = re.compile(rf'(<name>{prop}</name>\s*<pose>)[^<]*(</pose>)')
    if not pattern.search(sdf):
        return sdf
    zone = RANDOM_PROPS[prop]
    (x0, x1), (y0, y1) = zone['x'], zone['y']
    mode = mode.strip().lower()
    if mode == 'world':
        return sdf
    if mode == 'random':
        seed = int(seed) if seed.strip() else random.SystemRandom().randrange(1_000_000)
        rng = random.Random(seed)
        x, y = rng.uniform(x0, x1), rng.uniform(y0, y1)
        how = f'acak, {prop}_seed:={seed}'
    else:
        try:
            values = [float(v) for v in mode.split(',')]
            x, y = values if len(values) == 2 else (values[0], (y0 + y1) / 2)
        except ValueError:
            raise RuntimeError(f'{prop}:={mode} tidak valid. Pakai random, world, x,y, atau x')
        if not (x0 <= x <= x1 and y0 <= y <= y1):
            print(f'[sim.launch] PERINGATAN: {prop} ({x}, {y}) di luar zona rulebook '
                  f'x {x0}..{x1}, y {y0}..{y1}')
        how = 'manual'
    z = floor_z(x)
    yaw = zone['yaw']
    if yaw is None:
        yaw = random.Random(f'{x:.3f},{y:.3f}').uniform(-math.pi, math.pi)
    print(f'[sim.launch] {world_name}: {prop} di x={x:.2f} y={y:.2f} z={z:.3f} ({how})')
    return pattern.sub(rf'\g<1>{x:.3f} {y:.3f} {z:.4f} 0 0 {yaw:.4f}\g<2>', sdf)


def prepare_world(context, share, world):
    """Terapkan water_fx dan posisi prop acak. Kalau berubah, tulis salinan world ke /tmp."""
    with open(world) as fh:
        original = fh.read()
    name = os.path.splitext(os.path.basename(world))[0]
    sdf = apply_water_fx(original, name,
                         is_true(LaunchConfiguration('water_fx').perform(context)))
    floor_z = floor_z_func(share)
    for prop in RANDOM_PROPS:
        sdf = place_prop(sdf, name, prop,
                         LaunchConfiguration(prop).perform(context),
                         LaunchConfiguration(f'{prop}_seed').perform(context),
                         floor_z)
    if sdf == original:
        return world
    out = os.path.join(tempfile.gettempdir(), f'sauvc_{name}_{os.getuid()}.sdf')
    with open(out, 'w') as fh:
        fh.write(sdf)
    return out


def gazebo(context):
    share = get_package_share_directory(PKG)
    world = LaunchConfiguration('world').perform(context)
    if not os.path.isabs(world):
        world = os.path.join(share, 'worlds', world)
    world = prepare_world(context, share, world)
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
        DeclareLaunchArgument('orange_flare', default_value='random',
                              description='Posisi orange flare: random (zona rulebook), '
                                          'world (pose di file world), atau x,y'),
        DeclareLaunchArgument('orange_flare_seed', default_value='',
                              description='Seed posisi acak orange flare (kosong = acak tiap launch)'),
        DeclareLaunchArgument('nav_gate', default_value='random',
                              description='Posisi gate navigasi: random (garis gate rulebook), '
                                          'world (pose di file world), atau x (y tetap di garis)'),
        DeclareLaunchArgument('nav_gate_seed', default_value='',
                              description='Seed posisi acak gate navigasi (kosong = acak tiap launch)'),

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
