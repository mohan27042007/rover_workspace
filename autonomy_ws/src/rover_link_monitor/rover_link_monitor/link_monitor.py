"""link_monitor: measure what actually arrives from the camera Pi.

Run on the receiving machine (the laptop now, the main Pi later):

    ros2 run rover_link_monitor link_monitor
    ros2 run rover_link_monitor link_monitor --ros-args -p topics:="['/camera/camera/imu']"

Every `period` seconds it prints, per topic:
  rate (Hz), bandwidth (Mbit/s), latency (receive time minus the message's
  header stamp: mean / 95th percentile / max, in ms), the longest gap between
  two messages, and how many gaps were longer than `gap_factor` x the normal
  spacing. It also prints how much traffic each network interface received,
  so you can see the data uses the cable (eno1/eth0) and not Wi-Fi.

Messages are received raw (not decoded), so the monitor itself costs almost
no CPU even for depth images; the stamp is read straight from the bytes.

Latency is only meaningful when both clocks are synced (chrony/NTP). It
includes any clock offset between the two machines.

Each report is also appended to a CSV file (`csv_dir`), and a summary for the
whole run is printed on Ctrl-C.
"""
import csv
import math
import os
import signal
import socket
import struct
import sys
import tempfile
import time

import rclpy
from rclpy.signals import SignalHandlerOptions
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rosidl_runtime_py.utilities import get_message

DEFAULT_TOPICS = [
    '/camera/camera/depth/image_rect_raw',
    '/camera/camera/depth/camera_info',
    '/camera/camera/gyro/sample',
    '/camera/camera/accel/sample',
    '/camera/camera/color/image_raw',
    '/camera/points_lite',
    '/camera/obstacles',
    '/camera/drops',
]


def percentile(sorted_vals, q):
    if not sorted_vals:
        return float('nan')
    i = min(len(sorted_vals) - 1, max(0, int(math.ceil(q * len(sorted_vals))) - 1))
    return sorted_vals[i]


class TopicStats:
    MAX_KEEP = 50000   # latency samples kept for the whole-run summary

    def __init__(self, name):
        self.name = name
        self.type = None
        self.has_header = False
        self.last_arrival = None     # time of the newest message
        self.prev_last = None        # newest message of the previous window
        # current window
        self.w_arrivals = []
        self.w_bytes = 0
        self.w_lat = []
        # whole run
        self.n = 0
        self.bytes = 0
        self.first = None
        self.lat_all = []
        self.max_gap = 0.0
        self.gaps = 0

    def add(self, now, size, latency):
        if self.first is None:
            self.first = now
        if self.last_arrival is not None:
            self.max_gap = max(self.max_gap, now - self.last_arrival)
        self.last_arrival = now
        self.w_arrivals.append(now)
        self.w_bytes += size
        self.n += 1
        self.bytes += size
        if latency is not None:
            self.w_lat.append(latency)
            if len(self.lat_all) < self.MAX_KEEP:
                self.lat_all.append(latency)


class LinkMonitor(Node):
    def __init__(self):
        super().__init__('link_monitor')
        self.topics = list(self.declare_parameter('topics', DEFAULT_TOPICS).value)
        self.period = float(self.declare_parameter('period', 2.0).value)
        self.gap_factor = float(self.declare_parameter('gap_factor', 3.0).value)
        reliable = bool(self.declare_parameter('reliable', False).value)
        # Sender clock minus this machine's clock, if known (e.g. measured with a
        # UDP ping). Subtracted so latency shows the real delay, not clock error.
        self.clock_offset = float(self.declare_parameter('clock_offset_ms', 0.0).value) / 1000.0
        ifaces = list(self.declare_parameter('interfaces', ['']).value)
        csv_dir = os.path.expanduser(self.declare_parameter('csv_dir', '~/rover_link_logs').value)

        # Best effort matches both reliable and best-effort publishers and shows
        # what a sensor consumer (e.g. a costmap) would really get.
        self.qos = QoSProfile(
            history=HistoryPolicy.KEEP_LAST, depth=10,
            reliability=ReliabilityPolicy.RELIABLE if reliable else ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE)

        self.stats = {t: TopicStats(t) for t in self.topics}
        self.subs = {}
        self.ifaces = [i for i in ifaces if i] or sorted(
            i for i in os.listdir('/sys/class/net')
            if i != 'lo' and not i.startswith(('docker', 'veth', 'br-')))
        self.if_prev = {i: self.read_rx(i) for i in self.ifaces}
        self.if_start = dict(self.if_prev)
        self.t_start = time.time()
        self.t_window = time.time()

        os.makedirs(csv_dir, exist_ok=True)
        self.csv_path = os.path.join(csv_dir, time.strftime('link_%Y%m%d_%H%M%S.csv'))
        self.csv_file = open(self.csv_path, 'w', newline='')
        self.csv = csv.writer(self.csv_file)
        self.csv.writerow(['time_s', 'item', 'msgs', 'rate_hz', 'mbit_s', 'lat_mean_ms',
                           'lat_p95_ms', 'lat_max_ms', 'max_gap_ms', 'gaps'])

        self.create_timer(1.0, self.discover)
        self.create_timer(self.period, self.report)
        self.get_logger().info(
            f'watching {len(self.topics)} topics, interfaces {self.ifaces}, '
            f'QoS {"reliable" if reliable else "best effort"}; log: {self.csv_path}')
        self.discover()

    @staticmethod
    def read_rx(iface):
        try:
            with open(f'/sys/class/net/{iface}/statistics/rx_bytes') as f:
                return int(f.read())
        except OSError:
            return None

    def discover(self):
        """Subscribe to each watched topic once its type is known."""
        if len(self.subs) == len(self.topics):
            return
        types = dict(self.get_topic_names_and_types())
        for t in self.topics:
            if t in self.subs or t not in types:
                continue
            type_name = types[t][0]
            try:
                cls = get_message(type_name)
            except (AttributeError, ModuleNotFoundError, ValueError) as e:
                self.get_logger().warn(f'{t}: cannot load type {type_name}: {e}')
                continue
            st = self.stats[t]
            st.type = type_name
            fields = list(cls.get_fields_and_field_types().items())
            st.has_header = bool(fields) and fields[0] == ('header', 'std_msgs/Header')
            self.subs[t] = self.create_subscription(
                cls, t, lambda data, st=st: self.on_msg(st, data), self.qos, raw=True)
            self.get_logger().info(f'subscribed {t} [{type_name}]')

    def on_msg(self, st, data):
        now = time.time()
        latency = None
        if st.has_header and len(data) >= 12:
            # CDR: 4-byte encapsulation header (byte 1 = 1 -> little endian),
            # then header.stamp.sec (int32) and header.stamp.nanosec (uint32).
            fmt = '<iI' if data[1] == 1 else '>iI'
            sec, nsec = struct.unpack_from(fmt, data, 4)
            if sec > 0:
                latency = now - (sec + nsec * 1e-9 - self.clock_offset)
        st.add(now, len(data), latency)

    def report(self):
        now = time.time()
        dt = max(1e-6, now - self.t_window)
        self.t_window = now
        lines = [f'--- link report, {now - self.t_start:6.0f} s since start '
                 + '-' * 44,
                 f'{"topic":38s} {"Hz":>6s} {"Mbit/s":>7s} {"lat ms":>7s} {"p95":>6s} '
                 f'{"max":>6s} {"gap ms":>7s} {"gaps":>5s}']
        for t in self.topics:
            st = self.stats[t]
            if st.type is None:
                lines.append(f'{t:38s}   (not seen yet)')
                continue
            arr = st.w_arrivals
            n = len(arr)
            rate = n / dt
            mbit = st.w_bytes * 8 / dt / 1e6
            # Spacing between messages, including the step from the previous window.
            times = ([st.prev_last] if st.prev_last is not None else []) + arr
            diffs = [b - a for a, b in zip(times, times[1:])]
            # A topic that stopped shows up as a growing gap since its last message.
            since_last = now - st.last_arrival if st.last_arrival is not None else None
            candidates = diffs + ([since_last] if since_last is not None else [])
            max_gap = max(candidates) if candidates else float('nan')
            normal = sorted(diffs)[len(diffs) // 2] if diffs else None
            gaps = sum(1 for d in diffs if normal and d > self.gap_factor * normal)
            st.gaps += gaps
            lat = sorted(st.w_lat)
            lat_mean = 1000 * sum(lat) / len(lat) if lat else float('nan')
            lat_p95 = 1000 * percentile(lat, 0.95)
            lat_max = 1000 * lat[-1] if lat else float('nan')
            lines.append(f'{t:38s} {rate:6.1f} {mbit:7.2f} {lat_mean:7.1f} {lat_p95:6.1f} '
                         f'{lat_max:6.1f} {1000 * max_gap:7.0f} {gaps:5d}')
            self.csv.writerow([f'{now:.3f}', t, n, f'{rate:.2f}', f'{mbit:.3f}', f'{lat_mean:.2f}',
                               f'{lat_p95:.2f}', f'{lat_max:.2f}', f'{1000 * max_gap:.1f}', gaps])
            if arr:
                st.prev_last = arr[-1]
            st.w_arrivals, st.w_bytes, st.w_lat = [], 0, []
        parts = []
        for i in self.ifaces:
            rx = self.read_rx(i)
            prev = self.if_prev.get(i)
            if rx is not None and prev is not None:
                mbit = (rx - prev) * 8 / dt / 1e6
                parts.append(f'{i} {mbit:6.2f}')
                self.csv.writerow([f'{now:.3f}', f'iface:{i}', '', '', f'{mbit:.3f}', '', '', '', '', ''])
            self.if_prev[i] = rx
        lines.append('received per interface (Mbit/s): ' + '   '.join(parts))
        self.csv_file.flush()
        print('\n'.join(lines), flush=True)

    def summary(self):
        total = max(1e-6, time.time() - self.t_start)
        lines = [f'=== whole run: {total:.0f} s ===',
                 f'{"topic":38s} {"msgs":>7s} {"Hz":>6s} {"Mbit/s":>7s} {"lat p50":>8s} '
                 f'{"p95":>6s} {"max":>7s} {"worst gap ms":>12s} {"gaps":>5s}']
        for t in self.topics:
            st = self.stats[t]
            if not st.n:
                lines.append(f'{t:38s}   nothing received')
                continue
            span = max(1e-6, st.last_arrival - st.first)
            lat = sorted(st.lat_all)
            lat_max = 1000 * lat[-1] if lat else float('nan')
            lines.append(f'{t:38s} {st.n:7d} {st.n / span:6.1f} {st.bytes * 8 / span / 1e6:7.2f} '
                         f'{1000 * percentile(lat, 0.5):8.1f} {1000 * percentile(lat, 0.95):6.1f} '
                         f'{lat_max:7.1f} {1000 * st.max_gap:12.0f} {st.gaps:5d}')
        parts = []
        for i in self.ifaces:
            rx, start = self.read_rx(i), self.if_start.get(i)
            if rx is not None and start is not None:
                parts.append(f'{i} {(rx - start) / 1e6:.1f} MB')
        lines.append('received per interface, whole run: ' + '   '.join(parts))
        lines.append(f'log: {self.csv_path}')
        print('\n'.join(lines), flush=True)
        self.csv_file.close()


FASTDDS_TEMPLATE = """<?xml version="1.0" encoding="UTF-8"?>
<dds xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">
  <profiles>
    <transport_descriptors>
      <transport_descriptor>
        <transport_id>link_udp</transport_id>
        <type>UDPv4</type>
        <interfaceWhiteList><address>{ip}</address></interfaceWhiteList>
        <sendBufferSize>4194304</sendBufferSize>
        <receiveBufferSize>4194304</receiveBufferSize>
      </transport_descriptor>
    </transport_descriptors>
    <participant profile_name="rover_link_monitor" is_default_profile="true">
      <rtps>
        <userTransports><transport_id>link_udp</transport_id></userTransports>
        <useBuiltinTransports>false</useBuiltinTransports>
      </rtps>
    </participant>
  </profiles>
</dds>
"""
DEFAULT_LINK_IP = '10.10.0.1'   # receiver's address on the camera cable


def is_local_address(ip):
    try:
        with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as s:
            s.bind((ip, 0))
        return True
    except OSError:
        return False


def pin_to_link(argv):
    """Pin this process's ROS traffic to the camera cable.

    Not needed any more, so off by default: the camera Pi's netmask filter
    already keeps camera traffic on the cable (measured 2026-12-29: unpinned
    receiver, full rates, 0.1 MB on Wi-Fi). Running unpinned also tests the
    link exactly as Nav2 on the brain sees it. `--link-ip IP` still pins (e.g.
    `--link-ip 10.10.0.1`), but then the cable must be up when this starts,
    or Fast DDS refuses to create the node. Must run before rclpy.init().
    """
    ip = None
    if '--link-ip' in argv:
        i = argv.index('--link-ip')
        ip = argv[i + 1] if i + 1 < len(argv) else 'none'
        del argv[i:i + 2]
    if not ip or ip.lower() == 'none':
        return None
    if not is_local_address(ip):
        print(f'link_monitor: {ip} is not an address of this machine; not pinning', flush=True)
        return None
    path = os.path.join(tempfile.gettempdir(), f'rover_link_monitor_fastdds_{ip}.xml')
    with open(path, 'w') as f:
        f.write(FASTDDS_TEMPLATE.format(ip=ip))
    os.environ['FASTRTPS_DEFAULT_PROFILES_FILE'] = path
    os.environ['FASTDDS_DEFAULT_PROFILES_FILE'] = path
    return ip


def main():
    argv = list(sys.argv)
    ip = pin_to_link(argv)
    print(f'link_monitor: ROS traffic pinned to {ip}' if ip else
          'link_monitor: not pinned (all interfaces)', flush=True)
    # Handle Ctrl-C / SIGTERM ourselves. rclpy's own handler shuts the context
    # down AND re-raises KeyboardInterrupt a moment later, which landed in the
    # middle of the whole-run summary and cut it off (seen twice, 2026-12-30/31).
    stop = []
    signal.signal(signal.SIGINT, lambda *_: stop.append(1))
    signal.signal(signal.SIGTERM, lambda *_: stop.append(1))
    rclpy.init(args=argv, signal_handler_options=SignalHandlerOptions.NO)
    node = LinkMonitor()
    try:
        while not stop and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.2)
    except ExternalShutdownException:
        pass
    finally:
        signal.signal(signal.SIGINT, signal.SIG_IGN)
        node.summary()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
