#!/usr/bin/env python3
"""Preview & perekam kamera depan dan bawah Gazebo secara bersamaan ke 2 file terpisah.

Subscribe:
    /camera/<cam>/image_raw   (default cameras: [front, bottom])

Kontrol keyboard (di jendela OpenCV atau terminal jika interaktif):
    R         mulai / hentikan rekaman (menyimpan 2 file: <timestamp>_front.mp4 & <timestamp>_bottom.mp4)
    Q / Esc   keluar (menghentikan rekaman aktif dengan aman terlebih dahulu)
"""

from datetime import datetime
import os
import select
import sys
import threading
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

try:
    import termios
    import tty
except ImportError:  # pragma: no cover
    termios = None
    tty = None

WINDOW_NAME = 'SAUVC Gazebo Cameras [R: Record]'
PREVIEW_W = 480
PREVIEW_H = 360
BAR_H = 38


def image_to_bgr(msg: Image):
    """Konversi sensor_msgs/Image ke array BGR OpenCV."""
    enc = msg.encoding
    if enc in ('rgb8', 'bgr8'):
        channels = 3
    elif enc in ('rgba8', 'bgra8'):
        channels = 4
    elif enc == 'mono8':
        channels = 1
    else:
        return None

    img = np.frombuffer(msg.data, np.uint8).reshape(msg.height, msg.step)
    img = img[:, :msg.width * channels]
    if channels == 1:
        return cv2.cvtColor(img.reshape(msg.height, msg.width), cv2.COLOR_GRAY2BGR)
    img = img.reshape(msg.height, msg.width, channels)
    if enc == 'bgr8':
        return np.ascontiguousarray(img)
    if enc == 'rgb8':
        return cv2.cvtColor(img, cv2.COLOR_RGB2BGR)
    if enc == 'rgba8':
        return cv2.cvtColor(img, cv2.COLOR_RGBA2BGR)
    return cv2.cvtColor(img, cv2.COLOR_BGRA2BGR)


class CameraRecorder(Node):

    def __init__(self):
        super().__init__('camera_recorder')
        self.cameras = list(self.declare_parameter('cameras', ['front', 'bottom']).value)
        self.topic_suffix = self.declare_parameter('topic_suffix', 'image_raw').value
        self.output_dir = os.path.expanduser(
            self.declare_parameter('output_dir', '~/sim_recordings').value)
        self.fps = float(self.declare_parameter('fps', 30.0).value)
        self.codec = str(self.declare_parameter('codec', 'mp4v').value)
        self.ext = str(self.declare_parameter('ext', 'mp4').value).lstrip('.')
        show_param = str(self.declare_parameter('show', 'auto').value).lower()
        has_display = bool(os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY'))
        self.show = has_display if show_param == 'auto' else show_param in ('true', '1', 'yes', 'on')

        self.lock = threading.Lock()
        self.latest_frames = {cam: None for cam in self.cameras}
        self.recording = False
        self.session_stamp = ''
        self.record_start_t = 0.0
        self.writers = {}
        self.paths = {}
        self.frame_counts = {cam: 0 for cam in self.cameras}

        for cam in self.cameras:
            topic = f'/camera/{cam}/{self.topic_suffix}'
            self.create_subscription(
                Image, topic,
                lambda msg, cam=cam: self.on_image(cam, msg),
                qos_profile_sensor_data)

        self.get_logger().info(
            f'siap untuk kamera {self.cameras} (output: {self.output_dir}, '
            f'tekan R untuk rekam, jendela: {"ya" if self.show else "tidak"})')

    def _open_writer(self, cam: str, frame: np.ndarray):
        h, w = frame.shape[:2]
        os.makedirs(self.output_dir, exist_ok=True)
        path = os.path.join(self.output_dir, f'{self.session_stamp}_{cam}.{self.ext}')
        fourcc = cv2.VideoWriter_fourcc(*self.codec)
        writer = cv2.VideoWriter(path, fourcc, self.fps, (w, h))
        if not writer.isOpened() and (self.ext != 'avi' or self.codec != 'MJPG'):
            writer.release()
            path = os.path.join(self.output_dir, f'{self.session_stamp}_{cam}.avi')
            writer = cv2.VideoWriter(path, cv2.VideoWriter_fourcc(*'MJPG'), self.fps, (w, h))
        if not writer.isOpened():
            self.get_logger().error(f'gagal membuka file video untuk kamera {cam}: {path}')
            return None, None
        return writer, path

    def start_recording(self):
        with self.lock:
            if self.recording:
                return
            self.session_stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
            self.record_start_t = time.monotonic()
            self.recording = True
            self.writers = {}
            self.paths = {}
            self.frame_counts = {cam: 0 for cam in self.cameras}
            for cam, frame in self.latest_frames.items():
                if frame is not None:
                    writer, path = self._open_writer(cam, frame)
                    if writer is not None:
                        self.writers[cam] = writer
                        self.paths[cam] = path
            opened = list(self.paths.values())
        if opened:
            self.get_logger().info('MULAI REKAM: ' + ' | '.join(opened))
        else:
            self.get_logger().info(
                f'MULAI REKAM (menunggu frame kamera, folder: {self.output_dir})')

    def stop_recording(self):
        with self.lock:
            if not self.recording:
                return
            self.recording = False
            writers = self.writers
            paths = self.paths
            counts = dict(self.frame_counts)
            duration = time.monotonic() - self.record_start_t
            self.writers = {}
            self.paths = {}
        for writer in writers.values():
            writer.release()
        summary = ', '.join(
            f'{cam}={counts.get(cam, 0)} frame ({paths[cam]})'
            for cam in self.cameras if cam in paths)
        self.get_logger().info(f'REKAM BERHENTI ({duration:.1f} s): {summary or "belum ada frame"}')

    def toggle_recording(self):
        with self.lock:
            active = self.recording
        if active:
            self.stop_recording()
        else:
            self.start_recording()

    def on_image(self, cam: str, msg: Image):
        bgr = image_to_bgr(msg)
        if bgr is None:
            self.get_logger().error(f'encoding {msg.encoding} tidak didukung', once=True)
            return
        opened_path = None
        with self.lock:
            self.latest_frames[cam] = bgr
            if self.recording:
                writer = self.writers.get(cam)
                if writer is None:
                    writer, path = self._open_writer(cam, bgr)
                    if writer is not None:
                        self.writers[cam] = writer
                        self.paths[cam] = path
                        opened_path = path
                if writer is not None:
                    writer.write(bgr)
                    self.frame_counts[cam] += 1
        if opened_path:
            self.get_logger().info(f'MULAI REKAM {cam}: {opened_path}')

    def render_preview(self) -> np.ndarray:
        with self.lock:
            frames = {cam: (f.copy() if f is not None else None) for cam, f in self.latest_frames.items()}
            recording = self.recording
            elapsed = time.monotonic() - self.record_start_t if recording else 0.0
            counts = dict(self.frame_counts)
            stamp = self.session_stamp

        panels = []
        for cam in self.cameras:
            frame = frames.get(cam)
            if frame is None:
                panel = np.zeros((PREVIEW_H, PREVIEW_W, 3), dtype=np.uint8)
                cv2.putText(panel, f'Menunggu /camera/{cam}/{self.topic_suffix}...',
                            (18, PREVIEW_H // 2), cv2.FONT_HERSHEY_SIMPLEX,
                            0.55, (180, 180, 180), 1, cv2.LINE_AA)
            else:
                panel = cv2.resize(frame, (PREVIEW_W, PREVIEW_H), interpolation=cv2.INTER_AREA)
            cv2.putText(panel, cam.upper(), (12, 26), cv2.FONT_HERSHEY_SIMPLEX,
                        0.7, (0, 255, 0), 2, cv2.LINE_AA)
            if recording:
                cv2.circle(panel, (PREVIEW_W - 22, 20), 8, (0, 0, 255), -1)
            panels.append(panel)

        body = np.hstack(panels) if len(panels) > 1 else panels[0]
        bar = np.zeros((BAR_H, body.shape[1], 3), dtype=np.uint8)
        bar[:] = (35, 25, 25) if not recording else (25, 25, 80)
        if recording:
            mins, secs = divmod(int(elapsed), 60)
            cnt_txt = ' '.join(f'{c}:{counts.get(c, 0)}' for c in self.cameras)
            status = f'REC {mins:02d}:{secs:02d} | {cnt_txt} | {stamp}_*.{self.ext} | [R] Stop'
            color = (120, 140, 255)
        else:
            status = f'IDLE | Output: {self.output_dir} | Tekan [R] untuk rekam, [Q] keluar'
            color = (220, 220, 220)
        cv2.putText(bar, status, (12, 25), cv2.FONT_HERSHEY_SIMPLEX,
                    0.55, color, 1, cv2.LINE_AA)
        return np.vstack([bar, body])

    def destroy_node(self):
        self.stop_recording()
        if self.show:
            try:
                cv2.destroyAllWindows()
            except Exception:
                pass
        return super().destroy_node()


class TerminalKeyReader:
    """Membaca tombol tanpa Enter saat stdin adalah TTY (opsional)."""

    def __init__(self):
        self.active = bool(sys.stdin and sys.stdin.isatty() and termios and tty)
        self.old_settings = None

    def __enter__(self):
        if self.active:
            self.old_settings = termios.tcgetattr(sys.stdin.fileno())
            tty.setcbreak(sys.stdin.fileno())
        return self

    def __exit__(self, *_args):
        if self.active and self.old_settings is not None:
            termios.tcsetattr(sys.stdin.fileno(), termios.TCSADRAIN, self.old_settings)

    def poll(self):
        if not self.active:
            return None
        ready, _, _ = select.select([sys.stdin], [], [], 0)
        if ready:
            return sys.stdin.read(1)
        return None


def _spin_quietly(node: Node):
    try:
        rclpy.spin(node)
    except Exception:
        pass


def main(args=None):
    rclpy.init(args=args)
    node = CameraRecorder()
    spinner = threading.Thread(target=_spin_quietly, args=(node,), daemon=True)
    spinner.start()

    try:
        with TerminalKeyReader() as term:
            while rclpy.ok():
                term_key = term.poll()
                if term_key in ('r', 'R'):
                    node.toggle_recording()
                elif term_key in ('q', 'Q'):
                    break

                if node.show:
                    cv2.imshow(WINDOW_NAME, node.render_preview())
                    key = cv2.waitKey(30) & 0xFF
                    if key in (ord('r'), ord('R')):
                        node.toggle_recording()
                    elif key in (ord('q'), ord('Q'), 27):
                        break
                    if cv2.getWindowProperty(WINDOW_NAME, cv2.WND_PROP_VISIBLE) < 1:
                        break
                else:
                    time.sleep(0.03)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
