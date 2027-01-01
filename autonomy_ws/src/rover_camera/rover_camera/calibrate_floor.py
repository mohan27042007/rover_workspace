"""Measure the camera's height and tilt from the floor it sees.

Run on the camera Pi with the camera mounted and the rover on flat, open floor
(nothing in the lower half of the view for ~2 m):

    ros2 run rover_camera calibrate_floor                          # measure, print
    ros2 run rover_camera calibrate_floor --ros-args -p write:=true \
        -p cam_x:=0.31 -p cam_y:=0.0                               # measure + save

Then restart the camera: scripts/camera_ctl.sh restart

How: collects `frames` depth frames, takes the lower part of the image (the
floor), fits a plane with RANSAC and least squares. The plane gives the lens
height above the floor (cam_z) and the downward tilt (cam_pitch_deg) better
than a tape measure. cam_x / cam_y (where the camera sits relative to the
rover centre) cannot be seen from the floor: measure them with a tape and pass
them in. Sideways roll is reported; depth_obstacles assumes it is ~0, so remount
if it is more than ~2 degrees.

Only writes when the fit is good (enough floor, small residual), so a bad scene
can never overwrite a good calibration.
"""
import datetime
import math
import os
import re

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import CameraInfo, Image


def fit_plane(pts, iters=300, tol=0.015, rng=np.random.default_rng(0)):
    """RANSAC + least squares. Returns (n, d, inlier_mask) with n.p + d = 0, |n| = 1."""
    best = None
    for _ in range(iters):
        s = pts[rng.choice(len(pts), 3, replace=False)]
        n = np.cross(s[1] - s[0], s[2] - s[0])
        norm = np.linalg.norm(n)
        if norm < 1e-9:
            continue
        n /= norm
        d = -n @ s[0]
        inl = np.abs(pts @ n + d) < tol
        if best is None or inl.sum() > best.sum():
            best = inl
    p = pts[best]
    c = p.mean(axis=0)
    n = np.linalg.svd(p - c, full_matrices=False)[2][-1]   # full U would be N x N (26 GB)
    d = -n @ c
    inl = np.abs(pts @ n + d) < tol
    return n, d, inl


class CalibrateFloor(Node):
    def __init__(self):
        super().__init__('calibrate_floor')
        p = self.declare_parameter
        self.frames = int(p('frames', 30).value)
        self.rows_from = float(p('rows_from', 0.55).value)   # use image rows below 55 %
        self.stride = int(p('stride', 4).value)
        self.max_range = float(p('max_range', 2.5).value)
        self.write = bool(p('write', False).value)
        self.cam_x = p('cam_x', float('nan')).value
        self.cam_y = p('cam_y', float('nan')).value
        self.info = None
        self.pts = []
        self.n_frames = 0
        self.done = False
        self.create_subscription(CameraInfo, '/camera/camera/depth/camera_info',
                                 self.on_info, qos_profile_sensor_data)
        self.create_subscription(Image, '/camera/camera/depth/image_rect_raw',
                                 self.on_depth, qos_profile_sensor_data)
        self.get_logger().info(f'collecting {self.frames} depth frames of the floor...')

    def on_info(self, msg):
        self.info = msg

    def on_depth(self, msg):
        if self.done or self.info is None or msg.encoding != '16UC1':
            return
        k = self.info.k
        fx, fy, cx, cy = k[0], k[4], k[2], k[5]
        img = np.frombuffer(msg.data, dtype=np.uint16).reshape(msg.height, msg.width)
        v0 = int(msg.height * self.rows_from)
        sub = img[v0::self.stride, ::self.stride].astype(np.float64) / 1000.0
        vv, uu = np.mgrid[v0:msg.height:self.stride, 0:msg.width:self.stride]
        ok = (sub > 0.25) & (sub < self.max_range)
        z = sub[ok]
        x = (uu[ok] - cx) / fx * z
        y = (vv[ok] - cy) / fy * z
        self.pts.append(np.column_stack([x, y, z]))
        self.n_frames += 1
        if self.n_frames >= self.frames:
            self.done = True
            self.finish()

    def finish(self):
        log = self.get_logger()
        pts = np.concatenate(self.pts)
        if len(pts) > 60000:
            pts = pts[np.random.default_rng(1).choice(len(pts), 60000, replace=False)]
        if len(pts) < 2000:
            log.error(f'only {len(pts)} valid floor points: is the camera looking at the floor?')
            return
        n, d, inl = fit_plane(pts)
        if d < 0:                       # make n point from the floor up to the camera
            n, d = -n, -d
        rms = float(np.sqrt(np.mean((pts[inl] @ n + d) ** 2)))
        ratio = float(inl.mean())
        height = float(d)
        pitch = math.degrees(math.asin(max(-1.0, min(1.0, -n[2]))))
        roll = math.degrees(math.atan2(n[0], -n[1]))
        log.info(f'floor fit: {len(pts)} points, {ratio * 100:.0f} % on the plane, '
                 f'rms {rms * 1000:.1f} mm')
        log.info(f'  cam_z (lens height)      = {height:.3f} m')
        log.info(f'  cam_pitch_deg (down)     = {pitch:.1f} deg')
        log.info(f'  roll (should be ~0)      = {roll:.1f} deg')
        good = ratio > 0.6 and rms < 0.010 and 0.05 < height < 1.5 and -10 < pitch < 80
        if abs(roll) > 2.0:
            log.warn('camera is rolled sideways by more than 2 deg: level the mount, '
                     'depth_obstacles assumes no roll')
        if not good:
            log.error('fit NOT good enough (need >60 % on the plane, rms < 10 mm). '
                      'Clear the floor in front of the rover and try again. Nothing written.')
            return
        if not self.write:
            log.info('not saved (add -p write:=true, plus -p cam_x:=... -p cam_y:=... from a tape)')
            return
        self.save(height, pitch, roll)

    def save(self, height, pitch, roll):
        log = self.get_logger()
        share_cfg = os.path.join(get_package_share_directory('rover_camera'),
                                 'config', 'depth_obstacles.yaml')
        path = os.path.realpath(share_cfg)      # with --symlink-install: the source file
        with open(path) as f:
            text = f.read()
        stamp = datetime.date.today().isoformat()

        def set_value(text, key, value, note):
            pat = re.compile(rf'^(\s*{key}:\s*)[-+0-9.eE]+(.*)$', re.M)
            if not pat.search(text):
                raise RuntimeError(f'{key} not found in {path}')
            return pat.sub(lambda m: f'{m.group(1)}{value}   # {note}', text, count=1)

        text = set_value(text, 'cam_z', f'{height:.3f}', f'lens height, calibrated {stamp}')
        text = set_value(text, 'cam_pitch_deg', f'{pitch:.1f}',
                         f'down tilt, calibrated {stamp} (roll {roll:.1f} deg)')
        if not math.isnan(self.cam_x):
            text = set_value(text, 'cam_x', f'{self.cam_x:.3f}', f'm forward of rover centre, tape {stamp}')
        if not math.isnan(self.cam_y):
            text = set_value(text, 'cam_y', f'{self.cam_y:.3f}', f'm left of rover centre, tape {stamp}')
        with open(path + '.new', 'w') as f:
            f.write(text)
        os.replace(path + '.new', path)
        log.info(f'saved to {path}. Restart the camera: scripts/camera_ctl.sh restart')


def main():
    rclpy.init()
    node = CalibrateFloor()
    try:
        while rclpy.ok() and not node.done:
            rclpy.spin_once(node, timeout_sec=0.5)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
