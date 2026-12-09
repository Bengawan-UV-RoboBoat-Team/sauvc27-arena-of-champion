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
  ros2 launch sauvc_sim sim.launch.py world:=sauvc_arena.sdf drums:=2                # drum biru di slot 2 (0..3)
  ros2 launch sauvc_sim sim.launch.py world:=sauvc_arena.sdf drums_seed:=42          # urutan warna drum acak sama lagi

spawn (default start_zone): posisi awal AUV di world arena. start_zone = pose sauvc_auv di file world
(starting zone main arena). qualification = misi kualifikasi: menempel dinding dangkal (x = 0)
menghadap +x ke gate kualifikasi lajur qual_lane (1, 2, 3; default 2 = tengah, y = 0).
  ros2 launch sauvc_sim sim.launch.py world:=sauvc_arena.sdf spawn:=qualification
  ros2 launch sauvc_sim sim.launch.py world:=sauvc_arena.sdf spawn:=qualification qual_lane:=1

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

# Spawn misi kualifikasi (rulebook 8.1: AUV harus menyentuh dinding saat mulai).
# Ujung belakang mesh ROV v3 di x = -0.3315 (frame model), muka dinding dangkal di x = 0
# -> origin AUV di x = 0.335 (celah 3.5 mm). Yaw 0 = menghadap +x ke gate.
QUAL_SPAWN_X = 0.335
QUAL_SPAWN_Z = -0.2

DRUM_NAMES = ('drum_blue', 'drum_red_1', 'drum_red_2', 'drum_red_3')
DRUM_DX = (-2.7, -0.9, 0.9, 2.7)   # posisi relatif terhadap tengah target_zone (8 x 2 m)
MAT_THICKNESS = 0.015
DRUM_RADIUS = 0.30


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


def pose_pattern(name):
    return re.compile(rf'(<name>{name}</name>\s*<pose>)([^<]*)(</pose>)')


def place_prop(sdf, world_name, prop, mode, seed, floor_z, placed):
    """Atur pose prop: random (dalam zona RANDOM_PROPS), world (biarkan), atau posisi manual.
    placed: {prop: (x, y, radius)} prop yang sudah ditaruh; diisi juga dengan prop ini."""
    pattern = pose_pattern(prop)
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


def place_drums(sdf, world_name, mode, seed, placed):
    """Acak urutan warna 4 drum (1 biru + 3 merah) di atas target_zone setiap run."""
    matches = {name: pose_pattern(name).search(sdf) for name in DRUM_NAMES}
    if not all(matches.values()):
        return sdf
    mat_match = pose_pattern('target_zone').search(sdf)
    if mat_match:
        mx, my, mz, *_, myaw = (float(v) for v in mat_match.group(2).split())
        slots = [(mx + dx * math.cos(myaw), my + dx * math.sin(myaw), mz + MAT_THICKNESS, myaw)
                 for dx in DRUM_DX]
    else:
        slots = []
        for name in DRUM_NAMES:
            vals = [float(v) for v in matches[name].group(2).split()]
            slots.append((vals[0], vals[1], vals[2], vals[5] if len(vals) >= 6 else 0.0))

    mode = mode.strip().lower()
    if mode == 'world':
        for name in DRUM_NAMES:
            x, y = (float(v) for v in matches[name].group(2).split()[:2])
            placed[name] = (x, y, DRUM_RADIUS)
        return sdf
    if mode == 'random':
        seed = int(seed) if seed.strip() else random.SystemRandom().randrange(1_000_000)
        rng = random.Random(seed)
        order = list(range(len(DRUM_NAMES)))
        rng.shuffle(order)
        how = f'acak, drums_seed:={seed}'
    else:
        try:
            blue_slot = int(mode)
        except ValueError:
            blue_slot = -1
        if not 0 <= blue_slot < len(DRUM_NAMES):
            raise RuntimeError(f'drums:={mode} tidak valid. Pakai random, world, atau 0..3')
        order = [blue_slot] + [i for i in range(len(DRUM_NAMES)) if i != blue_slot]
        how = 'manual'

    for name, slot_idx in zip(DRUM_NAMES, order):
        x, y, z, yaw = slots[slot_idx]
        placed[name] = (x, y, DRUM_RADIUS)
        sdf = pose_pattern(name).sub(
            rf'\g<1>{x:.3f} {y:.3f} {z:.4f} 0 0 {yaw:.4f}\g<3>', sdf)
    bx, by, _, _ = slots[order[0]]
    print(f'[sim.launch] {world_name}: drum_blue di slot {order[0]} x={bx:.2f} y={by:.2f} ({how})')
    return sdf


def place_auv(sdf, world_name, spawn, lane):
    """Pose awal AUV: start_zone (pose di file world) atau qualification (dinding, hadap gate)."""
    spawn = spawn.strip().lower()
    if spawn == 'start_zone':
        return sdf
    if spawn != 'qualification':
        raise RuntimeError(f'spawn:={spawn} tidak valid. Pakai start_zone atau qualification')
    auv = pose_pattern('sauvc_auv')
    gate = pose_pattern(f'qual_gate_{lane.strip()}').search(sdf)
    if not auv.search(sdf) or not gate:
        raise RuntimeError(f'spawn:=qualification butuh include sauvc_auv dan qual_gate_{lane} '
                           f'di world {world_name} (qual_lane 1, 2, atau 3)')
    y = float(gate.group(2).split()[1])
    print(f'[sim.launch] {world_name}: AUV spawn qualification lajur {lane} '
          f'x={QUAL_SPAWN_X} y={y:.3f}, menghadap +x (heading SITL 90)')
    return auv.sub(rf'\g<1>{QUAL_SPAWN_X} {y:.3f} {QUAL_SPAWN_Z} 0 0 0\g<3>', sdf)


def prepare_world(context, share, world):
    """Terapkan water_fx dan posisi prop acak. Kalau berubah, tulis salinan world ke /tmp."""
    with open(world) as fh:
        original = fh.read()
    name = os.path.splitext(os.path.basename(world))[0]
    sdf = apply_water_fx(original, name,
                         is_true(LaunchConfiguration('water_fx').perform(context)))
    sdf = place_auv(sdf, name,
                    LaunchConfiguration('spawn').perform(context),
                    LaunchConfiguration('qual_lane').perform(context))
    floor_z = floor_z_func(share)
    placed = {}
    sdf = place_drums(sdf, name,
                      LaunchConfiguration('drums').perform(context),
                      LaunchConfiguration('drums_seed').perform(context),
                      placed)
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


def recorder_nodes(context):
    mode = LaunchConfiguration('recorder').perform(context).strip().lower()
    if mode not in ('auto', 'true', '1', 'yes', 'on', 'false', '0', 'no', 'off'):
        raise RuntimeError(f'recorder:={mode} tidak valid. Pakai auto, true, atau false')
    cameras_on = is_true(LaunchConfiguration('cameras').perform(context))
    has_display = bool(os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY'))
    gui_on = is_true(LaunchConfiguration('gui').perform(context))
    enable = (cameras_on and gui_on and has_display) if mode == 'auto' else is_true(mode)
    if not enable:
        return []
    return [Node(
        package=PKG,
        executable='camera_recorder.py',
        name='camera_recorder',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'output_dir': LaunchConfiguration('record_dir').perform(context),
        }],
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
        DeclareLaunchArgument('spawn', default_value='start_zone',
                              description='Posisi awal AUV: start_zone (pose di file world) atau '
                                          'qualification (menempel dinding, menghadap gate kualifikasi)'),
        DeclareLaunchArgument('qual_lane', default_value='2',
                              description='Lajur gate kualifikasi untuk spawn:=qualification: 1, 2, 3'),
        DeclareLaunchArgument('cameras', default_value='true',
                              description='Kamera depan & bawah dengan pembiasan air '
                                          '-> /camera/front|bottom/image_raw'),
        DeclareLaunchArgument('recorder', default_value='auto',
                              description='Jendela preview & perekam kamera (tombol R): '
                                          'auto (nyala saat cameras & gui aktif), true, atau false'),
        DeclareLaunchArgument('record_dir', default_value=os.path.expanduser('~/sim_recordings'),
                              description='Folder output file rekaman kamera'),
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
        DeclareLaunchArgument('drums', default_value='random',
                              description='Urutan warna 4 drum di mat hijau: random (acak tiap run), '
                                          'world (pose di file world), atau slot drum biru 0..3'),
        DeclareLaunchArgument('drums_seed', default_value='',
                              description='Seed urutan acak warna drum (kosong = acak tiap launch)'),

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
        OpaqueFunction(function=recorder_nodes),
    ])
