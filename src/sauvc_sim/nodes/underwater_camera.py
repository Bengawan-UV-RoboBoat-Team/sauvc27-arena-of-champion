#!/usr/bin/env python3
"""Kamera bawah air: gambar pinhole dari Gazebo -> gambar seperti webcam di balik jendela datar.

Gazebo Harmonic (ogre2) tidak mendukung distorsi lensa, jadi pembiasan dihitung di sini:
    subscribe  /sim/camera/<cam>/image_pinhole   (kamera Gazebo, pinhole, focal f_w = n * f_a)
    publish    /camera/<cam>/image_raw           (topic sama dengan robot sungguhan)

Pemetaan per piksel keluaran (hukum Snell, jendela datar tipis, lihat tools/camera_refraction.py):
    tan(theta_a) = r_out / f_a                     sudut sinar di udara (di dalam housing)
    sin(theta_w) = sin(theta_a) / n                sudut sinar di air
    r_in = f_in * tan(theta_w)                     posisi di gambar pinhole Gazebo
Hasilnya: FOV menyempit (H 70.4 -> 51.3 derajat), tengah diperbesar ~n kali, pinggir pincushion.

Parameter:
    cameras            nama kamera, mis. [front, bottom]
    hfov_air_deg       HFOV kamera di udara (C920: 70.42)
    render_hfov_rad    horizontal_fov sensor Gazebo (harus sama dengan model.sdf)
    refractive_index   indeks bias air (1.333)
"""

import math

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


class UnderwaterCamera(Node):

    def __init__(self):
        super().__init__('underwater_camera')
        self.cameras = self.declare_parameter('cameras', ['front', 'bottom']).value
        self.hfov_air = math.radians(self.declare_parameter('hfov_air_deg', 70.42).value)
        self.render_hfov = self.declare_parameter('render_hfov_rad', 0.97377).value
        self.n = self.declare_parameter('refractive_index', 1.333).value
        self.maps = {}   # (width, height) -> (map_x, map_y)
        self.pubs = {}
        for cam in self.cameras:
            self.pubs[cam] = self.create_publisher(
                Image, f'/camera/{cam}/image_raw', qos_profile_sensor_data)
            self.create_subscription(
                Image, f'/sim/camera/{cam}/image_pinhole',
                lambda msg, cam=cam: self.on_image(cam, msg), qos_profile_sensor_data)
        self.get_logger().info(
            f'kamera {self.cameras}: HFOV udara {math.degrees(self.hfov_air):.1f} deg, '
            f'n {self.n} -> HFOV di air {math.degrees(self.water_hfov()):.1f} deg')

    def water_hfov(self):
        return 2 * math.asin(math.sin(self.hfov_air / 2) / self.n)

    def remap_tables(self, width, height):
        key = (width, height)
        if key not in self.maps:
            f_out = (width / 2) / math.tan(self.hfov_air / 2)
            f_in = (width / 2) / math.tan(self.render_hfov / 2)
            cx, cy = (width - 1) / 2, (height - 1) / 2
            u, v = np.meshgrid(np.arange(width) - cx, np.arange(height) - cy)
            tan_a = np.hypot(u, v) / f_out
            sin_w = np.sin(np.arctan(tan_a)) / self.n
            tan_w = np.tan(np.arcsin(sin_w))
            # Arah (azimut) tidak berubah oleh jendela datar, hanya jarak dari tengah.
            scale = np.where(tan_a > 0, tan_w / np.maximum(tan_a, 1e-12), 1 / self.n) * f_in / f_out
            self.maps[key] = ((u * scale + cx).astype(np.float32),
                              (v * scale + cy).astype(np.float32))
        return self.maps[key]

    def on_image(self, cam, msg):
        channels = {'rgb8': 3, 'bgr8': 3, 'rgba8': 4, 'bgra8': 4, 'mono8': 1}.get(msg.encoding)
        if channels is None:
            self.get_logger().error(f'encoding {msg.encoding} tidak didukung', once=True)
            return
        img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
        img = img[:, :msg.width * channels].reshape(msg.height, msg.width, channels)
        map_x, map_y = self.remap_tables(msg.width, msg.height)
        out = cv2.remap(img, map_x, map_y, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)

        res = Image()
        res.header.stamp = msg.header.stamp
        res.header.frame_id = f'{cam}_camera_link'   # sama dengan cameras.yaml di robot
        res.height, res.width = out.shape[:2]
        res.encoding = msg.encoding
        res.step = res.width * channels
        res.data = out.tobytes()
        self.pubs[cam].publish(res)


def main():
    rclpy.init()
    node = UnderwaterCamera()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
