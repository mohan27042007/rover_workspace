"""How fast the rover really moves over the ground, from the D435i colour camera
(an optical mouse: the sand's grain slides through the picture as the rover drives).

Why: the wheels say how fast they turn, not how fast the rover moves. When the rover
pushes against a rock the wheels keep turning and the rover stands still; in arcs it
slides sideways, which the wheels never see. Both make the position estimate run away.

How: two ground patches ahead of the rover (left and right of centre) are resampled
from the image into a top-down grid of `cell`-metre cells, using the camera's pose from
TF and its intrinsics (flat ground assumed). Each new frame's patches are compared with
the previous frame's by phase correlation (numpy FFT only). The previous frame is
sampled with the cells turned by the gyro's turn over that frame, so what is left is the
straight motion: forward and sideways speed over the ground.

  in:  /camera/camera/color/image_raw    rgb8 (424x240 on the real D435i and in the sim)
       /camera/camera/color/camera_info
       /imu/gyro                         gyro with its bias removed (gyro_bias, main Pi);
       /camera/camera/gyro/sample        the raw gyro, only while /imu/gyro is not coming
       TF base_link -> colour optical frame and -> gyro frame (static)
  out: /camera/ground_flow  geometry_msgs/TwistWithCovarianceStamped in base_link:
                            linear.x forward, linear.y sideways (m/s) from the ground,
                            angular.z from the gyro. Only published when both patches
                            find the same clear match (featureless ground, a rock in the
                            patch or blur -> nothing is published for that frame).
A few percent of one Pi core: four 32x32 FFTs per frame, numpy only.
"""
import math

import numpy as np
import rclpy
from geometry_msgs.msg import TwistWithCovarianceStamped
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, Imu
from tf2_ros import Buffer, TransformListener


def quat_matrix(q):
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


def phase_shift(a, b, window):
    """Shift s (cells, axis 0 then 1) such that b(p) ~ a(p - s), and the peak height
    (1 = identical, ~0.05 = no match)."""
    fa = np.fft.fft2((a - a.mean()) * window)
    fb = np.fft.fft2((b - b.mean()) * window)
    r = fb * np.conj(fa)
    r /= np.abs(r) + 1e-9
    c = np.real(np.fft.ifft2(r))
    i, j = np.unravel_index(np.argmax(c), c.shape)
    n0, n1 = c.shape
    peak = c[i, j]

    def sub(cm, c0, cp):                      # parabola through the peak and neighbours
        d = cm - 2 * c0 + cp
        return 0.0 if abs(d) < 1e-12 else 0.5 * (cm - cp) / d
    di = sub(c[(i - 1) % n0, j], peak, c[(i + 1) % n0, j])
    dj = sub(c[i, (j - 1) % n1], peak, c[i, (j + 1) % n1])
    si = i + di if i < n0 // 2 else i + di - n0
    sj = j + dj if j < n1 // 2 else j + dj - n1
    return np.array([si, sj]), float(peak)


class GroundFlow(Node):
    def __init__(self):
        super().__init__('ground_flow')
        p = lambda name, default: self.declare_parameter(name, default).value
        self.cell = float(p('cell', 0.01))                 # m per grid cell
        self.n = int(p('cells', 32))                       # patch = n x n cells
        self.patch_x = float(p('patch_x', 0.0))            # m ahead; 0 = from the view
        self.patch_y = float(p('patch_y', 0.2))            # m left/right of centre
        self.min_peak = float(p('min_peak', 0.15))
        self.max_disagree = float(p('max_disagree', 0.015))  # m, left vs right patch
        self.var = float(p('speed_variance', 4e-4))        # (0.02 m/s)^2
        self.image_topic = p('image_topic', '/camera/camera/color/image_raw')
        self.info_topic = p('info_topic', '/camera/camera/color/camera_info')

        self.pub = self.create_publisher(TwistWithCovarianceStamped, '/camera/ground_flow', 10)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_subscription(CameraInfo, self.info_topic, self.on_info, qos_profile_sensor_data)
        self.create_subscription(Image, self.image_topic, self.on_image, qos_profile_sensor_data)
        # the turn correction needs the gyro WITHOUT its bias: 0.002 rad/s of bias looks
        # like 2.6 mm/s of sideways slide on a patch 1.3 m ahead, and the EKF adds it up
        # while the rover stands still. /imu/gyro (gyro_bias, main Pi) first; the raw gyro
        # only if that stops coming, so this node never depends on the main Pi to run.
        self.create_subscription(Imu, '/imu/gyro', lambda m: self.on_gyro(m, True),
                                 qos_profile_sensor_data)
        self.create_subscription(Imu, '/camera/camera/gyro/sample', lambda m: self.on_gyro(m, False),
                                 qos_profile_sensor_data)
        self.t_clean = -1e9                  # last bias-free gyro message
        self.K = None
        self.cam = None                      # (R base<-optical, t) of the colour camera
        self.gyro_R = None
        self.yaw_rate = 0.0
        self.centres = None
        self.window = np.outer(np.hanning(self.n), np.hanning(self.n))
        self.prev = None                     # (stamp, grey image)
        self.stats = [0, 0]                  # frames, published
        self.create_timer(30.0, self.report)

    def on_info(self, msg):
        self.K = np.array(msg.k, dtype=float).reshape(3, 3)
        self.size = (msg.width, msg.height)

    def on_gyro(self, msg, clean):
        now = self.get_clock().now().nanoseconds * 1e-9
        if clean:
            self.t_clean = now
        elif now - self.t_clean < 0.5:
            return                           # the bias-free one is coming: use that
        if self.gyro_R is None:
            try:
                t = self.tf_buffer.lookup_transform('base_link', msg.header.frame_id, Time())
            except Exception:
                return
            self.gyro_R = quat_matrix(t.transform.rotation)
        w = self.gyro_R @ np.array([msg.angular_velocity.x, msg.angular_velocity.y,
                                    msg.angular_velocity.z])
        self.yaw_rate = float(w[2])

    def setup(self, frame):
        try:
            t = self.tf_buffer.lookup_transform('base_link', frame, Time())
        except Exception:
            return False
        R = quat_matrix(t.transform.rotation)
        c = np.array([t.transform.translation.x, t.transform.translation.y,
                      t.transform.translation.z])
        self.cam = (R, c)
        w, h = self.size
        if self.patch_x <= 0.0:
            # where the image row at 70 % of the height meets the ground
            ray = R @ np.linalg.solve(self.K, np.array([w / 2, 0.7 * h, 1.0]))
            if ray[2] >= -1e-3:
                self.get_logger().error('the camera does not see the ground ahead')
                return False
            self.patch_x = float(c[0] + ray[0] * (-c[2] / ray[2]))
        half = (self.n - 1) / 2 * self.cell
        g = np.arange(self.n) * self.cell - half
        self.gx, self.gy = np.meshgrid(g, g, indexing='ij')    # axis 0 = x, axis 1 = y
        self.centres = [(self.patch_x, self.patch_y), (self.patch_x, -self.patch_y)]
        self.get_logger().info(
            f'ground patches {self.n}x{self.n} cells of {self.cell * 100:.0f} cm at '
            f'x={self.patch_x:.2f} m, y=+-{self.patch_y:.2f} m')
        return True

    def sample(self, img, cx, cy, turn=0.0):
        """Grey values at the patch cells (ground, base_link). With `turn`, the cells are
        first turned by that angle about base_link: after the rover turns by +turn, the
        ground now under cell p was under cell R(turn) p in the frame before."""
        x, y = cx + self.gx, cy + self.gy
        if turn:
            c, s = math.cos(turn), math.sin(turn)
            x, y = c * x - s * y, s * x + c * y
        R, t = self.cam
        P = np.stack([x.ravel() - t[0], y.ravel() - t[1], -t[2] * np.ones(x.size)])
        q = self.K @ (R.T @ P)
        u, v = q[0] / q[2], q[1] / q[2]
        h, w = img.shape
        if q[2].min() <= 0 or u.min() < 0 or v.min() < 0 or u.max() > w - 2 or v.max() > h - 2:
            return None
        u0, v0 = np.floor(u).astype(int), np.floor(v).astype(int)
        fu, fv = u - u0, v - v0
        val = (img[v0, u0] * (1 - fu) * (1 - fv) + img[v0, u0 + 1] * fu * (1 - fv)
               + img[v0 + 1, u0] * (1 - fu) * fv + img[v0 + 1, u0 + 1] * fu * fv)
        return val.reshape(self.n, self.n)

    def on_image(self, msg):
        if self.K is None or msg.encoding not in ('rgb8', 'bgr8'):
            return
        if self.cam is None and not self.setup(msg.header.frame_id):
            return
        img = np.frombuffer(bytes(msg.data), np.uint8).reshape(msg.height, msg.width, 3)
        grey = img.astype(np.float32).mean(axis=2)
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        prev, self.prev = self.prev, (stamp, grey)
        if prev is None:
            return
        dt = stamp - prev[0]
        if not 0.02 < dt < 0.3:
            return
        self.stats[0] += 1
        turn = self.yaw_rate * dt
        shifts = []
        for cx, cy in self.centres:
            a = self.sample(prev[1], cx, cy, turn)
            b = self.sample(grey, cx, cy)
            if a is None or b is None or a.std() < 0.5 or b.std() < 0.5:
                return
            s, peak = phase_shift(a, b, self.window)
            if peak < self.min_peak:
                return
            shifts.append(s * self.cell)
        if np.abs(shifts[0] - shifts[1]).max() > self.max_disagree:
            return
        s = (shifts[0] + shifts[1]) / 2           # metres the ground moved (x, y)
        out = TwistWithCovarianceStamped()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = 'base_link'
        out.twist.twist.linear.x = float(-s[0] / dt)
        out.twist.twist.linear.y = float(-s[1] / dt)
        out.twist.twist.angular.z = self.yaw_rate
        cov = [0.0] * 36
        cov[0] = cov[7] = self.var
        cov[14] = cov[21] = cov[28] = 1e6
        cov[35] = 1e6                              # yaw rate: use the gyro itself
        out.twist.covariance = cov
        self.pub.publish(out)
        self.stats[1] += 1

    def report(self):
        f, ok = self.stats
        if f:
            self.get_logger().info(f'ground matched in {ok}/{f} frames ({100 * ok / f:.0f} %)')
        self.stats = [0, 0]


def main():
    rclpy.init()
    node = GroundFlow()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        try:
            node.destroy_node()
            rclpy.try_shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
