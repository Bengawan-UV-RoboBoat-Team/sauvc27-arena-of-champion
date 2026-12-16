#!/usr/bin/env python3
"""Mirror perintah gerak dari AUV simulasi (/mavros) ke real AUV (/real/mavros).

Opsi 1 (2 MAVROS paralel):
    - Stack simulasi tetap memakai /mavros (terhubung ke ArduSub SITL + Gazebo).
    - MAVROS kedua di namespace /real terhubung ke Cube Orange asli lewat USB.
    - Node ini meneruskan arming, mode (default MANUAL untuk uji aman di darat),
      dan MANUAL_CONTROL 20 Hz ke /real/mavros secara bersamaan.

PERINGATAN KESELAMATAN:
    Lepas baling-baling saat menguji di darat. Saat node dimatikan (Ctrl-C),
    node mengirim perintah netral dan disarm ke Cube asli.
"""

import time

from mavros_msgs.msg import ManualControl, State
from mavros_msgs.srv import CommandBool, SetMode
import rclpy
from rclpy.node import Node


def clamp(v, lo, hi):
    return max(lo, min(hi, v))


class RealAuvMirror(Node):

    def __init__(self):
        super().__init__('real_auv_mirror')
        p = self.declare_parameter
        self.sim_ns = str(p('sim_ns', '/mavros').value).rstrip('/')
        self.real_ns = str(p('real_ns', '/real/mavros').value).rstrip('/')
        self.real_mode = str(p('real_mode', 'MANUAL').value).strip()
        self.scale = clamp(float(p('scale', 1.0).value), 0.0, 1.0)
        self.rate_hz = float(p('rate_hz', 20.0).value)
        self.cmd_timeout_s = float(p('cmd_timeout_s', 0.5).value)
        self.sync_arm = bool(p('sync_arm', True).value)

        self.sim_state = State()
        self.real_state = State()
        self.last_mc = None
        self.last_mc_t = 0.0
        self.last_mode_req_t = 0.0
        self.last_arm_req_t = 0.0
        self.mode_future = None
        self.arm_future = None
        self.last_sim_connected = False
        self.last_real_connected = False

        self.create_subscription(State, f'{self.sim_ns}/state', self.on_sim_state, 10)
        self.create_subscription(State, f'{self.real_ns}/state', self.on_real_state, 10)
        self.create_subscription(
            ManualControl, f'{self.sim_ns}/manual_control/send', self.on_sim_mc, 10)

        self.mc_pub = self.create_publisher(
            ManualControl, f'{self.real_ns}/manual_control/send', 10)
        self.arm_cli = self.create_client(CommandBool, f'{self.real_ns}/cmd/arming')
        self.mode_cli = self.create_client(SetMode, f'{self.real_ns}/set_mode')

        self.create_timer(1.0 / max(1.0, self.rate_hz), self.tick)
        self.get_logger().info(
            f'mirror aktif: {self.sim_ns} -> {self.real_ns} '
            f'(real_mode={self.real_mode}, scale={self.scale:.2f}, sync_arm={self.sync_arm})')

    def on_sim_state(self, msg: State):
        if msg.connected != self.last_sim_connected:
            self.last_sim_connected = msg.connected
            self.get_logger().info(
                f'sim {self.sim_ns}: {"tersambung" if msg.connected else "terputus"}')
        self.sim_state = msg

    def on_real_state(self, msg: State):
        if msg.connected != self.last_real_connected:
            self.last_real_connected = msg.connected
            self.get_logger().info(
                f'real {self.real_ns}: {"tersambung" if msg.connected else "terputus"} '
                f'(mode={msg.mode}, armed={msg.armed})')
        self.real_state = msg

    def on_sim_mc(self, msg: ManualControl):
        self.last_mc = msg
        self.last_mc_t = time.monotonic()

    def _publish_neutral(self):
        out = ManualControl()
        out.header.stamp = self.get_clock().now().to_msg()
        out.x = 0.0
        out.y = 0.0
        out.z = 500.0
        out.r = 0.0
        out.buttons = 0
        self.mc_pub.publish(out)

    def _publish_scaled(self, src: ManualControl):
        out = ManualControl()
        out.header.stamp = self.get_clock().now().to_msg()
        out.x = clamp(float(src.x) * self.scale, -1000.0, 1000.0)
        out.y = clamp(float(src.y) * self.scale, -1000.0, 1000.0)
        out.z = clamp(500.0 + (float(src.z) - 500.0) * self.scale, 0.0, 1000.0)
        out.r = clamp(float(src.r) * self.scale, -1000.0, 1000.0)
        out.buttons = src.buttons
        self.mc_pub.publish(out)

    def _want_mode(self) -> str:
        if self.real_mode.lower() == 'mirror':
            return self.sim_state.mode
        return self.real_mode

    def _check_futures(self):
        if self.mode_future is not None and self.mode_future.done():
            try:
                res = self.mode_future.result()
                if not res.mode_sent:
                    self.get_logger().warning('real set_mode ditolak oleh FCU', throttle_duration_sec=2.0)
            except Exception as exc:
                self.get_logger().warning(f'real set_mode gagal: {exc}', throttle_duration_sec=2.0)
            self.mode_future = None

        if self.arm_future is not None and self.arm_future.done():
            try:
                res = self.arm_future.result()
                if not res.success:
                    self.get_logger().warning(
                        f'real arming ditolak (result={res.result})', throttle_duration_sec=2.0)
            except Exception as exc:
                self.get_logger().warning(f'real arming gagal: {exc}', throttle_duration_sec=2.0)
            self.arm_future = None

    def tick(self):
        now = time.monotonic()
        self._check_futures()

        fresh_mc = (self.last_mc is not None) and ((now - self.last_mc_t) <= self.cmd_timeout_s)
        if self.sim_state.armed and self.real_state.connected and self.real_state.armed and fresh_mc:
            self._publish_scaled(self.last_mc)
        else:
            self._publish_neutral()

        if not self.real_state.connected:
            return

        want_mode = self._want_mode()
        if want_mode and self.real_state.mode != want_mode:
            if self.mode_future is None and (now - self.last_mode_req_t) >= 1.0:
                if self.mode_cli.service_is_ready():
                    req = SetMode.Request()
                    req.custom_mode = want_mode
                    self.mode_future = self.mode_cli.call_async(req)
                    self.last_mode_req_t = now
                    self.get_logger().info(f'kirim mode real AUV -> {want_mode}')

        if not self.sync_arm:
            return

        want_arm = bool(self.sim_state.armed)
        # Jangan arm real AUV sebelum mode sesuai target (mis. MANUAL), agar aman di darat.
        if want_arm and want_mode and self.real_state.mode != want_mode:
            return
        if self.real_state.armed != want_arm:
            if self.arm_future is None and (now - self.last_arm_req_t) >= 1.0:
                if self.arm_cli.service_is_ready():
                    req = CommandBool.Request()
                    req.value = want_arm
                    self.arm_future = self.arm_cli.call_async(req)
                    self.last_arm_req_t = now
                    self.get_logger().info(
                        f'kirim {"arm" if want_arm else "disarm"} ke real AUV')

    def safe_stop(self):
        try:
            self._publish_neutral()
            if self.real_state.connected and self.real_state.armed and self.arm_cli.service_is_ready():
                req = CommandBool.Request()
                req.value = False
                fut = self.arm_cli.call_async(req)
                rclpy.spin_until_future_complete(self, fut, timeout_sec=1.0)
        except Exception:
            pass


def main(args=None):
    rclpy.init(args=args)
    node = RealAuvMirror()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.safe_stop()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
