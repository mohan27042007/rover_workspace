"""Rear camera: Raspberry Pi Camera v1.3 (OV5647) -> /rear_camera/image/compressed

Watches the bucket for manual (telerobotic) driving. No extra installs: it
reads raw frames with v4l2-ctl and makes JPEGs with OpenCV, both already on
the camera Pi. (The ROS camera_ros / libcamera driver crashes on a Pi 4 with
the ROS build, tested 2026-12-31.)

ON DEMAND: the camera only runs while someone subscribes. Nobody watching =
no capture, ~0 % CPU. Subscribe again and it starts within ~1 s, plus a few
seconds for the sensor's auto exposure to settle.

    ros2 run rover_camera rear_camera --ros-args --params-file config/rear_camera.yaml

The sensor does exposure, gain and white balance itself (its own on-chip
auto modes). There is no Pi image processor here, so colours come out a bit
blue-green; `color_balance` evens them out (grey-world, nearly free).
Measured on the camera Pi: 320x240 at 10 fps = ~8 % of one core, ~0.4 Mbit/s.
"""
import glob
import os
import re
import subprocess
import threading
import time

import cv2
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CompressedImage

# Sensor Bayer order -> OpenCV conversion. OpenCV names the pattern by the
# second row, so a GBRG sensor (OV5647) is OpenCV's "GR". Checked by eye on
# a real frame: orange tape came out orange.
BAYER = {'GB10': cv2.COLOR_BayerGR2BGR, 'BG10': cv2.COLOR_BayerRG2BGR,
         'RG10': cv2.COLOR_BayerBG2BGR, 'BA10': cv2.COLOR_BayerGB2BGR}
# (row, col) of the blue, green, green, red pixel inside each 2x2 Bayer cell.
# GB10 = rows "G B / R G" (OV5647).
SUPERPIXEL = {'GB10': ((0, 1), (0, 0), (1, 1), (1, 0)),
              'BG10': ((0, 0), (0, 1), (1, 0), (1, 1)),
              'RG10': ((1, 1), (0, 1), (1, 0), (0, 0)),
              'BA10': ((1, 0), (0, 0), (1, 1), (0, 1))}


def find_device(kind, name_part):
    """/dev/<kind>N whose kernel name contains name_part (e.g. video*, 'unicam')."""
    for path in sorted(glob.glob(f'/sys/class/video4linux/{kind}*')):
        try:
            with open(os.path.join(path, 'name')) as f:
                if name_part in f.read():
                    return '/dev/' + os.path.basename(path)
        except OSError:
            pass
    return None


class RearCamera(Node):
    def __init__(self):
        super().__init__('rear_camera')
        p = self.declare_parameter
        self.video = str(p('video_device', '').value)        # '' = find unicam
        self.subdev = str(p('sensor_device', '').value)      # '' = find ov5647
        self.width = int(p('capture_width', 640).value)
        self.height = int(p('capture_height', 480).value)
        self.pixfmt = str(p('pixel_format', 'GB10').value)
        self.out_w = int(p('width', 320).value)
        self.out_h = int(p('height', 240).value)
        self.fps = float(p('fps', 10.0).value)
        self.quality = int(p('jpeg_quality', 70).value)
        self.flip_h = bool(p('flip_horizontal', False).value)
        self.flip_v = bool(p('flip_vertical', False).value)
        self.balance = bool(p('color_balance', True).value)
        self.gamma = float(p('gamma', 1.0).value)
        self.idle_stop_s = float(p('idle_stop_s', 3.0).value)
        self.frame_id = str(p('frame_id', 'rear_camera_link').value)

        if self.pixfmt not in BAYER:
            raise ValueError(f'pixel_format must be one of {list(BAYER)}')
        self.pub = self.create_publisher(CompressedImage, 'image/compressed',
                                         qos_profile_sensor_data)
        self.proc = None
        self.frame_bytes = self.stride = 0
        self.last_wanted = 0.0
        self.next_try = 0.0
        self.warned = False
        self.gains = np.ones(3, np.float32)
        self.lut = None
        self.n_out = 0
        self.create_timer(0.5, self.watch)
        self.get_logger().info(
            f'rear camera ready: {self.out_w}x{self.out_h} @ {self.fps:g} fps, '
            f'starts when someone subscribes to {self.pub.topic_name}')

    # ---------- start / stop on demand ----------
    def watch(self):
        now = time.monotonic()
        if self.pub.get_subscription_count() > 0:
            self.last_wanted = now
            if (self.proc is None or self.proc.poll() is not None) and now >= self.next_try:
                self.start()
        elif self.proc is not None and now - self.last_wanted > self.idle_stop_s:
            self.stop('nobody watching')

    def v4l2(self, *args):
        return subprocess.run(['v4l2-ctl', *args], capture_output=True, text=True, timeout=5)

    def start(self):
        self.next_try = time.monotonic() + 3.0
        video = self.video or find_device('video', 'unicam')
        subdev = self.subdev or find_device('v4l-subdev', 'ov5647')
        if not video or not subdev:
            if not self.warned:
                self.get_logger().warn('Pi camera not found (no unicam / ov5647 device); retrying')
                self.warned = True
            return
        try:
            # Make the SENSOR run at exactly `fps` (frame time = lines x line
            # time), so no frame is read only to be thrown away. A longer
            # frame also lets auto exposure use longer exposures in dim light.
            ctl = self.v4l2('-d', subdev, '-C', 'pixel_rate,horizontal_blanking').stdout
            rate = int(re.search(r'pixel_rate:\s*(\d+)', ctl).group(1))
            hblank = int(re.search(r'horizontal_blanking:\s*(\d+)', ctl).group(1))
            vblank = max(24, round(rate / ((self.width + hblank) * self.fps)) - self.height)
            # The sensor's own auto exposure, gain and white balance.
            r = self.v4l2('-d', subdev, '-c', f'vertical_blanking={vblank}',
                          '-c', 'auto_exposure=0', '-c', 'gain_automatic=1',
                          '-c', 'white_balance_automatic=1')
            if r.returncode:
                self.get_logger().warn(f'sensor controls: {r.stderr.strip()}')
            r = self.v4l2('-d', video, '--set-fmt-video='
                          f'width={self.width},height={self.height},pixelformat={self.pixfmt}')
            if r.returncode:
                raise RuntimeError(r.stderr.strip())
            fmt = self.v4l2('-d', video, '--get-fmt-video').stdout
            self.stride = int(re.search(r'Bytes per Line\s*:\s*(\d+)', fmt).group(1))
            self.frame_bytes = int(re.search(r'Size Image\s*:\s*(\d+)', fmt).group(1))
            self.proc = subprocess.Popen(
                ['v4l2-ctl', '-d', video, '--stream-mmap', '--stream-to=-'],
                stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, bufsize=0)
        except (OSError, RuntimeError, AttributeError, subprocess.TimeoutExpired) as e:
            self.get_logger().warn(f'could not start the Pi camera: {e}; retrying')
            self.proc = None
            return
        self.warned = False
        threading.Thread(target=self.read_frames, args=(self.proc,), daemon=True).start()
        self.get_logger().info(f'streaming ({video}, {self.width}x{self.height} {self.pixfmt})')

    def stop(self, why):
        proc, self.proc = self.proc, None
        if proc is not None and proc.poll() is None:
            proc.terminate()
            try:
                proc.wait(timeout=2)
            except subprocess.TimeoutExpired:
                proc.kill()
        self.get_logger().info(f'stopped ({why})')

    def read_frames(self, proc):
        """Read each raw frame into one reused buffer and publish it at once."""
        size = self.frame_bytes
        buf = bytearray(size)
        view = memoryview(buf)
        while proc.poll() is None:
            got = 0
            while got < size:
                n = proc.stdout.readinto(view[got:])
                if not n:
                    return
                got += n
            try:
                self.publish_frame(buf, self.get_clock().now().to_msg())
            except Exception as e:          # never let one bad frame kill the camera
                self.get_logger().warn(f'frame dropped: {e}', throttle_duration_sec=5.0)

    # ---------- raw -> JPEG ----------
    def make_lut(self):
        x = np.arange(256, dtype=np.float32) / 255.0
        lut = np.empty((1, 256, 3), np.uint8)
        for c in range(3):
            y = np.clip(x * self.gains[c], 0, 1) ** (1.0 / self.gamma)
            lut[0, :, c] = (y * 255 + 0.5).astype(np.uint8)
        self.lut = lut

    def publish_frame(self, data, stamp):
        raw = np.frombuffer(data, dtype='<u2').reshape(self.height, self.stride // 2)[:, :self.width]
        if self.out_w * 2 == self.width and self.out_h * 2 == self.height:
            # Half size: each 2x2 Bayer cell becomes one pixel. No interpolation
            # needed, ~4x less work than converting the full frame and shrinking.
            ch = SUPERPIXEL[self.pixfmt]
            b, g1, g2, r = (raw[y::2, x::2] for (y, x) in ch)
            bgr = np.dstack([b >> 2, (g1.astype(np.uint16) + g2) >> 3, r >> 2]).astype(np.uint8)
        else:
            bgr = cv2.cvtColor((raw >> 2).astype(np.uint8), BAYER[self.pixfmt])
            bgr = cv2.resize(bgr, (self.out_w, self.out_h), interpolation=cv2.INTER_AREA)
        if self.flip_h or self.flip_v:
            code = -1 if (self.flip_h and self.flip_v) else (1 if self.flip_h else 0)
            bgr = cv2.flip(bgr, code)
        if self.balance and self.n_out % 15 == 0:               # grey world, ~1x a second
            means = bgr.reshape(-1, 3).mean(axis=0).astype(np.float32) + 1.0
            want = np.clip(means.mean() / means, 0.5, 2.5)
            self.gains = 0.7 * self.gains + 0.3 * want
            self.make_lut()
        if (self.balance or self.gamma != 1.0) and self.lut is None:
            self.make_lut()
        if self.lut is not None:
            bgr = cv2.LUT(bgr, self.lut)
        ok, jpg = cv2.imencode('.jpg', bgr, [cv2.IMWRITE_JPEG_QUALITY, self.quality])
        if not ok:
            return
        msg = CompressedImage()
        msg.header.stamp = stamp
        msg.header.frame_id = self.frame_id
        msg.format = 'jpeg'
        msg.data = jpg.tobytes()
        self.pub.publish(msg)
        self.n_out += 1


def main():
    rclpy.init()
    node = RearCamera()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.stop('shutting down')
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
