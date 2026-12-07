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
  ros2 launch sauvc_sim sim.launch.py world:=sauvc_arena.sdf flare_red:=40,3         # flare merah di x,y tetap
  ros2 launch sauvc_sim sim.launch.py world:=sauvc_arena.sdf flare_blue_seed:=7      # flare biru acak yang sama lagi

cameras (default true): kamera depan & bawah AUV. Gazebo merender pinhole, node underwater_camera
menambahkan pembiasan air (Snell) dan publish /camera/front/image_raw, /camera/bottom/image_raw
(sama dengan robot). false = node tidak jalan (sensor Gazebo tetap merender).

gpu (default auto): GPU untuk render Gazebo (GUI + kamera). auto = NVIDIA lewat PRIME offload kalau
driver NVIDIA ada (/proc/driver/nvidia), selain itu GPU default (di laptop hybrid: Intel bawaan).
nvidia / default = paksa. Di laptop ini NVIDIA ~3x lebih cepat merender kamera daripada Intel.

water_fx (default true): air kolam realistis (riak, kaustik, ubin, kabut air) di world yang
memakai model://sauvc_water. Visual saja, fisika sama. Saat jalan: scripts/water_fx.sh on|off.

orange_flare / nav_gate / flare_red / flare_yellow / flare_blue (default random): posisi prop arena
di world yang punya include bernama sama. random = acak dalam zona rulebook (RANDOM_PROPS), seed dicetak di log supaya bisa diulang
dengan <prop>_seed. world = pakai pose di file world. Atau isi posisi manual: x,y (orange_flare)
atau x (nav_gate, y tetap di garis gate). z otomatis = tinggi lantai di posisi x.
Posisi acak tidak bertumpuk: tiap prop menjaga jarak (radius + CLEARANCE) dari prop yang
sudah ditaruh lebih dulu (urutan RANDOM_PROPS).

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
                            IncludeLaunchDescription, OpaqueFunction, SetEnvironmentVariable)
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
# radius = jari-jari jejak prop di lantai (m), untuk menjaga jarak antar prop acak.
# Urutan penting: prop di bawah menghindari prop di atasnya.
RANDOM_PROPS = {
    # Rulebook 9.1 / Figure 5: zona 4-8 m dari dinding sisi starting zone (y = -12.5), x dari
    # batas qualification arena (10) sampai dinding kanan (50). Margin 0.5 m dari gate
    # qualification (x = 10) dan dinding.
    'orange_flare': {'x': (10.5, 49.5), 'y': (-8.5, -4.5), 'yaw': None, 'radius': 0.2},
    # Rulebook 9.1 / Figure 5: garis ~12 m dari dinding sisi starting zone (y = -0.5), sepanjang
    # main arena 28 m dari dinding kanan (x = 22 .. 50). Margin 1 m untuk kotak dasar gate.
    # yaw +90 derajat: AUV lewat searah +y, tiang merah di -x.
    'nav_gate': {'x': (23.0, 49.0), 'y': (-0.5, -0.5), 'yaw': 1.5708, 'radius': 1.0},
    # Rulebook "Flares": flare merah, kuning, biru di mana saja di main arena (x = 22 .. 50,
    # 28 m dari dinding kanan), lebar penuh kolam. Margin 0.5 m dari dinding dan batas arena.
    'flare_red': {'x': (22.5, 49.5), 'y': (-12.0, 12.0), 'yaw': None, 'radius': 0.15},
    'flare_yellow': {'x': (22.5, 49.5), 'y': (-12.0, 12.0), 'yaw': None, 'radius': 0.15},
    'flare_blue': {'x': (22.5, 49.5), 'y': (-12.0, 12.0), 'yaw': None, 'radius': 0.15},
}
CLEARANCE = 1.0      # jarak bebas minimum antar jejak prop acak (m), supaya AUV bisa lewat di antaranya
MAX_TRIES = 1000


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


def too_close(x, y, radius, placed):
    """Prop lain yang terlalu dekat dengan (x, y), atau None."""
    for other, (ox, oy, oradius) in placed.items():
        if math.hypot(x - ox, y - oy) < radius + oradius + CLEARANCE:
            return other
    return None


def place_prop(sdf, world_name, prop, mode, seed, floor_z, placed):
    """Atur pose prop: random (dalam zona RANDOM_PROPS), world (biarkan), atau posisi manual.
    placed: {prop: (x, y, radius)} prop yang sudah ditaruh; diisi juga dengan prop ini."""
    pattern = re.compile(rf'(<name>{prop}</name>\s*<pose>)([^<]*)(</pose>)')
    match = pattern.search(sdf)
    if not match:
        return sdf
    zone = RANDOM_PROPS[prop]
    (x0, x1), (y0, y1) = zone['x'], zone['y']
    radius = zone['radius']
    mode = mode.strip().lower()
    if mode == 'world':
        x, y = (float(v) for v in match.group(2).split()[:2])
        placed[prop] = (x, y, radius)
        return sdf
    if mode == 'random':
        seed = int(seed) if seed.strip() else random.SystemRandom().randrange(1_000_000)
        rng = random.Random(seed)
        for _ in range(MAX_TRIES):
            x, y = rng.uniform(x0, x1), rng.uniform(y0, y1)
            if not too_close(x, y, radius, placed):
                break
        else:
            raise RuntimeError(f'{prop}: tidak ada tempat kosong setelah {MAX_TRIES} percobaan')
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
        other = too_close(x, y, radius, placed)
        if other:
            print(f'[sim.launch] PERINGATAN: {prop} ({x}, {y}) terlalu dekat dengan {other}')
        how = 'manual'
    placed[prop] = (x, y, radius)
    z = floor_z(x)
    yaw = zone['yaw']
    if yaw is None:
        yaw = random.Random(f'{x:.3f},{y:.3f}').uniform(-math.pi, math.pi)
    print(f'[sim.launch] {world_name}: {prop} di x={x:.2f} y={y:.2f} z={z:.3f} ({how})')
    return pattern.sub(rf'\g<1>{x:.3f} {y:.3f} {z:.4f} 0 0 {yaw:.4f}\g<3>', sdf)


def prepare_world(context, share, world):
    """Terapkan water_fx dan posisi prop acak. Kalau berubah, tulis salinan world ke /tmp."""
    with open(world) as fh:
        original = fh.read()
    name = os.path.splitext(os.path.basename(world))[0]
    sdf = apply_water_fx(original, name,
                         is_true(LaunchConfiguration('water_fx').perform(context)))
    floor_z = floor_z_func(share)
    placed = {}
    for prop in RANDOM_PROPS:
        sdf = place_prop(sdf, name, prop,
                         LaunchConfiguration(prop).perform(context),
                         LaunchConfiguration(f'{prop}_seed').perform(context),
                         floor_z, placed)
    if sdf == original:
        return world
    out = os.path.join(tempfile.gettempdir(), f'sauvc_{name}_{os.getuid()}.sdf')
    with open(out, 'w') as fh:
        fh.write(sdf)
    return out


def gpu_env(context):
    """Env PRIME offload supaya Gazebo merender di GPU NVIDIA (laptop hybrid Intel + NVIDIA)."""
    mode = LaunchConfiguration('gpu').perform(context).strip().lower()
    if mode not in ('auto', 'nvidia', 'default'):
        raise RuntimeError(f'gpu:={mode} tidak valid. Pakai auto, nvidia, atau default')
    use_nvidia = mode == 'nvidia' or (mode == 'auto' and os.path.exists('/proc/driver/nvidia'))
    print(f'[sim.launch] GPU render: {"NVIDIA (PRIME offload)" if use_nvidia else "default"}')
    if not use_nvidia:
        return []
    return [SetEnvironmentVariable('__NV_PRIME_RENDER_OFFLOAD', '1'),
            SetEnvironmentVariable('__GLX_VENDOR_LIBRARY_NAME', 'nvidia')]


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
    return gpu_env(context) + [IncludeLaunchDescription(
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
        DeclareLaunchArgument('gpu', default_value='auto',
                              description='GPU render Gazebo: auto (NVIDIA kalau ada), nvidia, default'),
        DeclareLaunchArgument('cameras', default_value='true',
                              description='Kamera depan & bawah dengan pembiasan air '
                                          '-> /camera/front|bottom/image_raw'),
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
        *[arg for color in ('red', 'yellow', 'blue') for arg in (
            DeclareLaunchArgument(f'flare_{color}', default_value='random',
                                  description=f'Posisi flare {color}: random (main arena), '
                                              'world (pose di file world), atau x,y'),
            DeclareLaunchArgument(f'flare_{color}_seed', default_value='',
                                  description=f'Seed posisi acak flare {color} '
                                              '(kosong = acak tiap launch)'))],

        # Model & plugin ArduPilot. (Env hook package juga menambah path models.)
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.join(share, 'models')),
        AppendEnvironmentVariable('GZ_SIM_SYSTEM_PLUGIN_PATH', os.path.join(plugin_dir, 'build')),

        OpaqueFunction(function=gazebo),

        Node(package='ros_gz_bridge', executable='parameter_bridge', name='gz_bridge',
             output='screen',
             parameters=[{'config_file': os.path.join(share, 'config', 'bridge.yaml'),
                          'use_sim_time': True}],
             condition=IfCondition(LaunchConfiguration('bridge'))),
        Node(package=PKG, executable='underwater_camera.py', name='underwater_camera',
             output='screen', parameters=[{'use_sim_time': True}],
             condition=IfCondition(LaunchConfiguration('cameras'))),
    ])
