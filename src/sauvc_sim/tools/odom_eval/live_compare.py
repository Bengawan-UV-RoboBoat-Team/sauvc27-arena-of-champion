#!/usr/bin/env python3
"""Pantau localization saat sim jalan: /localization/odom vs /sim/ground_truth/odom, tiap 1 s.

Pakai (ROS_DOMAIN_ID sama dengan sim): python3 live_compare.py
Mencetak posisi odometri, posisi sebenarnya, error, sigma, kecepatan flow, dan /flares/map
(kalau flare_mapper jalan); bandingkan sendiri dengan posisi flare yang dicetak sim.launch.
Error baru bermakna kalau initial_xy localization_node = posisi spawn AUV.
"""
import math

import rclpy
from rclpy.executors import ExternalShutdownException
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data

try:
    from interfaces.msg import ObjectMap
except ImportError:           # repo AUV belum di-source: tanpa peta flare
    ObjectMap = None


def yaw(q):
    return math.degrees(math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))


class Live(Node):

    def __init__(self):
        super().__init__('odom_live_compare')
        self.gt = self.lo = self.fm = None
        self.err_max = 0.0
        self.create_subscription(Odometry, '/sim/ground_truth/odom', lambda m: setattr(self, 'gt', m),
                                 qos_profile_sensor_data)
        self.create_subscription(Odometry, '/localization/odom', lambda m: setattr(self, 'lo', m), 10)
        if ObjectMap is not None:
            self.create_subscription(ObjectMap, '/flares/map', lambda m: setattr(self, 'fm', m), 10)
        self.create_timer(1.0, self.show)

    def show(self):
        if self.lo is None:
            print('menunggu /localization/odom ...')
            return
        p, q = self.lo.pose.pose.position, self.lo.pose.pose.orientation
        sig = math.sqrt(max(self.lo.pose.covariance[0], self.lo.pose.covariance[7]))
        v = self.lo.twist.twist.linear
        line = (f'odom ({p.x:6.2f}, {p.y:6.2f}, {p.z:5.2f}) yaw {yaw(q):6.1f}  ±{sig:.2f} m  '
                f'v ({v.x:+.2f}, {v.y:+.2f})')
        if self.gt is not None:
            g, gq = self.gt.pose.pose.position, self.gt.pose.pose.orientation
            e = math.hypot(p.x - g.x, p.y - g.y)
            self.err_max = max(self.err_max, e)
            line += (f' | GT ({g.x:6.2f}, {g.y:6.2f}, {g.z:5.2f}) yaw {yaw(gq):6.1f} | '
                     f'err {e:.2f} m (maks {self.err_max:.2f}) dz {p.z - g.z:+.3f}')
        print(line)
        if self.fm is not None and self.fm.objects:
            print('   flare: ' + '  '.join(f'{o.label[6:]} ({o.x:.2f}, {o.y:.2f}) n={o.n_obs}'
                                          for o in self.fm.objects))


def main():
    rclpy.init()
    n = Live()
    n.set_parameters([rclpy.parameter.Parameter('use_sim_time', value=True)])
    try:
        rclpy.spin(n)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass


if __name__ == '__main__':
    main()
