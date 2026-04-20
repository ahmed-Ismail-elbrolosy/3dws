#!/usr/bin/env python3
"""TUI monitor for raw IMU + odometry data."""

import curses
import math
import threading
import time
from dataclasses import dataclass, field

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image, Imu, MagneticField


@dataclass
class ImuState:
    ax: float = 0.0; ay: float = 0.0; az: float = 0.0
    gx: float = 0.0; gy: float = 0.0; gz: float = 0.0
    ox: float = 0.0; oy: float = 0.0; oz: float = 0.0; ow: float = 1.0
    mx: float = 0.0; my: float = 0.0; mz: float = 0.0
    has_mag: bool = False
    stamp: float = 0.0
    hz: float = 0.0
    _last_stamps: list = field(default_factory=list)

    def update_hz(self, t: float):
        self._last_stamps.append(t)
        self._last_stamps = [s for s in self._last_stamps if t - s < 2.0]
        self.hz = len(self._last_stamps) / 2.0 if len(self._last_stamps) > 1 else 0.0


@dataclass
class OdomState:
    px: float = 0.0; py: float = 0.0; pz: float = 0.0
    ox: float = 0.0; oy: float = 0.0; oz: float = 0.0; ow: float = 1.0
    vx: float = 0.0; vy: float = 0.0; vz: float = 0.0
    wx: float = 0.0; wy: float = 0.0; wz: float = 0.0
    stamp: float = 0.0
    hz: float = 0.0
    _last_stamps: list = field(default_factory=list)

    def update_hz(self, t: float):
        self._last_stamps.append(t)
        self._last_stamps = [s for s in self._last_stamps if t - s < 2.0]
        self.hz = len(self._last_stamps) / 2.0 if len(self._last_stamps) > 1 else 0.0


@dataclass
class StreamState:
    stamp: float = 0.0
    hz: float = 0.0
    _last_stamps: list = field(default_factory=list)

    def update_hz(self, t: float):
        self._last_stamps.append(t)
        self._last_stamps = [s for s in self._last_stamps if t - s < 2.0]
        self.hz = len(self._last_stamps) / 2.0 if len(self._last_stamps) > 1 else 0.0


def quat_to_euler(x, y, z, w):
    roll  = math.atan2(2*(w*x + y*z), 1 - 2*(x*x + y*y))
    pitch = math.asin(max(-1.0, min(1.0, 2*(w*y - z*x))))
    yaw   = math.atan2(2*(w*z + x*y), 1 - 2*(y*y + z*z))
    return math.degrees(roll), math.degrees(pitch), math.degrees(yaw)


class MonitorNode(Node):
    def __init__(
        self,
        imu: ImuState,
        odom: OdomState,
        camera: StreamState,
        depth_raw: StreamState,
        depth_enh: StreamState,
        depth_sgbm: StreamState,
        lock: threading.Lock,
    ):
        super().__init__('odom_imu_monitor')
        self._imu = imu
        self._odom = odom
        self._camera = camera
        self._depth_raw = depth_raw
        self._depth_enh = depth_enh
        self._depth_sgbm = depth_sgbm
        self._lock = lock

        qos = rclpy.qos.QoSProfile(
            reliability=rclpy.qos.ReliabilityPolicy.BEST_EFFORT,
            history=rclpy.qos.HistoryPolicy.KEEP_LAST,
            depth=5)

        self.create_subscription(Imu, '/rov/stereo/imu/data_raw',   self._cb_imu,  qos)
        self.create_subscription(Odometry, '/rov/stereo/rtabmap/odom', self._cb_odom, qos)
        self.create_subscription(MagneticField, '/rov/stereo/imu/mag', self._cb_mag,  qos)
        self.create_subscription(Image, '/rov/stereo/left/image_raw', self._cb_camera, qos)
        self.create_subscription(Image, '/rov/stereo/depth', self._cb_depth_raw, qos)
        self.create_subscription(Image, '/rov/stereo/depth_enhanced', self._cb_depth_enh, qos)
        self.create_subscription(Image, '/rov/stereo/sgbm/depth', self._cb_depth_sgbm, qos)

    def _cb_imu(self, msg: Imu):
        t = time.monotonic()
        with self._lock:
            i = self._imu
            i.ax = msg.linear_acceleration.x
            i.ay = msg.linear_acceleration.y
            i.az = msg.linear_acceleration.z
            i.gx = math.degrees(msg.angular_velocity.x)
            i.gy = math.degrees(msg.angular_velocity.y)
            i.gz = math.degrees(msg.angular_velocity.z)
            i.ox = msg.orientation.x
            i.oy = msg.orientation.y
            i.oz = msg.orientation.z
            i.ow = msg.orientation.w
            i.stamp = t
            i.update_hz(t)

    def _cb_mag(self, msg: MagneticField):
        with self._lock:
            self._imu.mx = msg.magnetic_field.x * 1e6  # T → µT
            self._imu.my = msg.magnetic_field.y * 1e6
            self._imu.mz = msg.magnetic_field.z * 1e6
            self._imu.has_mag = True

    def _cb_odom(self, msg: Odometry):
        t = time.monotonic()
        with self._lock:
            o = self._odom
            o.px = msg.pose.pose.position.x
            o.py = msg.pose.pose.position.y
            o.pz = msg.pose.pose.position.z
            o.ox = msg.pose.pose.orientation.x
            o.oy = msg.pose.pose.orientation.y
            o.oz = msg.pose.pose.orientation.z
            o.ow = msg.pose.pose.orientation.w
            o.vx = msg.twist.twist.linear.x
            o.vy = msg.twist.twist.linear.y
            o.vz = msg.twist.twist.linear.z
            o.wx = math.degrees(msg.twist.twist.angular.x)
            o.wy = math.degrees(msg.twist.twist.angular.y)
            o.wz = math.degrees(msg.twist.twist.angular.z)
            o.stamp = t
            o.update_hz(t)

    def _cb_camera(self, _msg: Image):
        t = time.monotonic()
        with self._lock:
            self._camera.stamp = t
            self._camera.update_hz(t)

    def _cb_depth_raw(self, _msg: Image):
        t = time.monotonic()
        with self._lock:
            self._depth_raw.stamp = t
            self._depth_raw.update_hz(t)

    def _cb_depth_enh(self, _msg: Image):
        t = time.monotonic()
        with self._lock:
            self._depth_enh.stamp = t
            self._depth_enh.update_hz(t)

    def _cb_depth_sgbm(self, _msg: Image):
        t = time.monotonic()
        with self._lock:
            self._depth_sgbm.stamp = t
            self._depth_sgbm.update_hz(t)


def stale(stamp: float, threshold: float = 2.0) -> bool:
    return (time.monotonic() - stamp) > threshold if stamp > 0 else True


def draw(
    stdscr,
    imu: ImuState,
    odom: OdomState,
    camera: StreamState,
    depth_raw: StreamState,
    depth_enh: StreamState,
    depth_sgbm: StreamState,
    lock: threading.Lock,
):
    curses.curs_set(0)
    stdscr.nodelay(True)
    curses.start_color()
    curses.use_default_colors()
    curses.init_pair(1, curses.COLOR_CYAN,    -1)  # header
    curses.init_pair(2, curses.COLOR_GREEN,   -1)  # live
    curses.init_pair(3, curses.COLOR_RED,     -1)  # stale/warn
    curses.init_pair(4, curses.COLOR_YELLOW,  -1)  # label
    curses.init_pair(5, curses.COLOR_WHITE,   -1)  # value

    HDR   = curses.color_pair(1) | curses.A_BOLD
    LIVE  = curses.color_pair(2)
    STALE = curses.color_pair(3)
    LBL   = curses.color_pair(4)
    VAL   = curses.color_pair(5)

    def put(row, col, text, attr=0):
        try:
            stdscr.addstr(row, col, text, attr)
        except curses.error:
            pass

    def status_badge(stamp, hz, threshold=2.0):
        if stale(stamp, threshold):
            return (" NO DATA ", STALE)
        return (f" {hz:5.1f} Hz ", LIVE)

    while True:
        if stdscr.getch() == ord('q'):
            break

        with lock:
            i_snap = ImuState(**{k: v for k, v in imu.__dict__.items() if not k.startswith('_')})
            i_snap.hz  = imu.hz
            i_snap.stamp = imu.stamp
            o_snap = OdomState(**{k: v for k, v in odom.__dict__.items() if not k.startswith('_')})
            o_snap.hz  = odom.hz
            o_snap.stamp = odom.stamp
            c_snap = StreamState(**{k: v for k, v in camera.__dict__.items() if not k.startswith('_')})
            c_snap.hz = camera.hz
            c_snap.stamp = camera.stamp
            d_raw_snap = StreamState(**{k: v for k, v in depth_raw.__dict__.items() if not k.startswith('_')})
            d_raw_snap.hz = depth_raw.hz
            d_raw_snap.stamp = depth_raw.stamp
            d_enh_snap = StreamState(**{k: v for k, v in depth_enh.__dict__.items() if not k.startswith('_')})
            d_enh_snap.hz = depth_enh.hz
            d_enh_snap.stamp = depth_enh.stamp
            d_sgbm_snap = StreamState(**{k: v for k, v in depth_sgbm.__dict__.items() if not k.startswith('_')})
            d_sgbm_snap.hz = depth_sgbm.hz
            d_sgbm_snap.stamp = depth_sgbm.stamp

        stdscr.erase()
        h, w = stdscr.getmaxyx()

        # ── title bar ────────────────────────────────────────────────────
        title = " ROV · IMU + Odom Monitor  [q] quit "
        put(0, 0, title.ljust(w), HDR)

        # ── IMU section ──────────────────────────────────────────────────
        badge, battr = status_badge(i_snap.stamp, i_snap.hz)
        put(2, 2, "IMU  /rov/stereo/imu/data_raw", HDR)
        put(2, 35, badge, battr)

        roll, pitch, yaw = quat_to_euler(i_snap.ox, i_snap.oy, i_snap.oz, i_snap.ow)

        put(4,  2, "Accel (m/s²)", LBL)
        put(4, 20, f"X {i_snap.ax:+8.3f}  Y {i_snap.ay:+8.3f}  Z {i_snap.az:+8.3f}", VAL)

        put(5,  2, "Gyro  (°/s) ", LBL)
        put(5, 20, f"X {i_snap.gx:+8.3f}  Y {i_snap.gy:+8.3f}  Z {i_snap.gz:+8.3f}", VAL)

        put(6,  2, "Orient (°)  ", LBL)
        put(6, 20, f"R {roll:+8.2f}  P {pitch:+8.2f}  Y {yaw:+8.2f}", VAL)

        if i_snap.has_mag:
            put(7, 2, "Mag   (µT)  ", LBL)
            put(7, 20, f"X {i_snap.mx:+8.2f}  Y {i_snap.my:+8.2f}  Z {i_snap.mz:+8.2f}", VAL)

        # gravity magnitude (sanity check — should be ~9.81 at rest)
        g = math.sqrt(i_snap.ax**2 + i_snap.ay**2 + i_snap.az**2)
        g_color = VAL if abs(g - 9.81) < 1.0 else STALE
        put(8, 2, f"|g| = {g:.3f} m/s²  (expect ~9.81)", g_color)

        # ── Pipeline liveness section ────────────────────────────────────
        put(9, 2, "Pipeline Topic Liveness", HDR)

        badge, battr = status_badge(c_snap.stamp, c_snap.hz, threshold=1.0)
        put(10, 2, "Cam   /rov/stereo/left/image_raw", LBL)
        put(10, 38, badge, battr)

        badge, battr = status_badge(d_enh_snap.stamp, d_enh_snap.hz, threshold=1.0)
        put(11, 2, "Depth /rov/stereo/depth_enhanced", LBL)
        put(11, 38, badge, battr)

        badge, battr = status_badge(d_raw_snap.stamp, d_raw_snap.hz, threshold=1.0)
        put(12, 2, "Raw   /rov/stereo/depth", LBL)
        put(12, 38, badge, battr)

        badge, battr = status_badge(d_sgbm_snap.stamp, d_sgbm_snap.hz, threshold=1.0)
        put(13, 2, "SGBM  /rov/stereo/sgbm/depth", LBL)
        put(13, 38, badge, battr)

        # ── divider ──────────────────────────────────────────────────────
        put(14, 0, "─" * w, LBL)

        # ── Odom section ─────────────────────────────────────────────────
        badge, battr = status_badge(o_snap.stamp, o_snap.hz)
        put(15, 2, "Odom  /rov/stereo/rtabmap/odom", HDR)
        put(15, 35, badge, battr)

        oroll, opitch, oyaw = quat_to_euler(o_snap.ox, o_snap.oy, o_snap.oz, o_snap.ow)

        put(17, 2,  "Position (m)   ", LBL)
        put(17, 20, f"X {o_snap.px:+8.3f}  Y {o_snap.py:+8.3f}  Z {o_snap.pz:+8.3f}", VAL)

        put(18, 2,  "Orientation (°)", LBL)
        put(18, 20, f"R {oroll:+8.2f}  P {opitch:+8.2f}  Y {oyaw:+8.2f}", VAL)

        put(19, 2,  "Lin vel (m/s)  ", LBL)
        put(19, 20, f"X {o_snap.vx:+8.3f}  Y {o_snap.vy:+8.3f}  Z {o_snap.vz:+8.3f}", VAL)

        put(20, 2,  "Ang vel (°/s)  ", LBL)
        put(20, 20, f"X {o_snap.wx:+8.2f}  Y {o_snap.wy:+8.2f}  Z {o_snap.wz:+8.2f}", VAL)

        # ── footer ───────────────────────────────────────────────────────
        put(h - 1, 0, f" {time.strftime('%H:%M:%S')} ".ljust(w), HDR)

        stdscr.refresh()
        time.sleep(0.05)  # 20 fps redraw


def main():
    rclpy.init()
    imu  = ImuState()
    odom = OdomState()
    camera = StreamState()
    depth_raw = StreamState()
    depth_enh = StreamState()
    depth_sgbm = StreamState()
    lock = threading.Lock()

    node = MonitorNode(imu, odom, camera, depth_raw, depth_enh, depth_sgbm, lock)
    spin_thread = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin_thread.start()

    try:
        curses.wrapper(draw, imu, odom, camera, depth_raw, depth_enh, depth_sgbm, lock)
    finally:
        node.destroy_node()
        rclpy.shutdown()
        spin_thread.join(timeout=2.0)


if __name__ == '__main__':
    main()
