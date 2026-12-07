#!/usr/bin/env python3
"""
F1TENTH V4: Disparity Extender + lap timer (terminal dashboard).
Multi-car version: scan/drive/odom topics and a label are parameters.

Example (one instance per car):
  python3 disparity_multi.py --ros-args -r __node:=opp2_ctrl \
      -p scan_topic:=/opp2/scan -p drive_topic:=/opp2/drive \
      -p odom_topic:=/opp2/odom -p label:=opp2 -p max_speed:=3.0

Live tuning example:
  ros2 param set /opp2_ctrl max_speed 3.5
"""

import math
import time

import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
from nav_msgs.msg import Odometry
from ackermann_msgs.msg import AckermannDriveStamped

TIFFANY = '\033[38;2;10;186;181m'   # Tiffany blue #0ABAB5 (truecolor terminals)
RED = '\033[91m'
BOLD = '\033[1m'
RESET = '\033[0m'
STAR = '\u2605'


class LapTimer:
    """Counts laps by detecting crossings of a virtual start/finish line.

    The line passes through the spawn point and is perpendicular to the
    initial heading of the car. The car must drive in the direction it
    initially faces for laps to be counted.
    """

    def __init__(self, half_width, arm_distance, min_lap_time, launch_speed=0.3):
        self.half_width = half_width
        self.arm_distance = arm_distance
        self.min_lap_time = min_lap_time
        self.launch_speed = launch_speed

        self.origin = None
        self.hx = 1.0
        self.hy = 0.0
        self.prev_s = 0.0
        self.armed = False
        self.lap_start = None
        self.launched = False
        self.peak = 0.0
        self.lowest = float('inf')

    def _reset_stats(self, speed):
        self.peak = speed
        self.lowest = float('inf')
        self.launched = True if speed >= 1.0 else False

    def line_coords(self, x, y):
        """(s, d): distance along / lateral to the start line frame."""
        dx = x - self.origin[0]
        dy = y - self.origin[1]
        s = dx * self.hx + dy * self.hy
        d = -dx * self.hy + dy * self.hx
        return s, d

    def update(self, t, x, y, yaw, speed):
        """Returns a dict when a lap has just been completed, else None."""
        if self.origin is None:
            self.origin = (x, y)
            self.hx, self.hy = math.cos(yaw), math.sin(yaw)
            self.prev_s = 0.0
            return None

        s, d = self.line_coords(x, y)
        dist = math.hypot(x - self.origin[0], y - self.origin[1])

        # Lap 1 starts the moment the car begins to move.
        if self.lap_start is None:
            if speed > self.launch_speed:
                self.lap_start = t
                self._reset_stats(speed)
            self.prev_s = s
            return None

        self.peak = max(self.peak, speed)
        if self.launched:
            self.lowest = min(self.lowest, speed)
        elif speed >= 1.0:                      # ignore the standing start
            self.launched = True

        if dist > self.arm_distance:
            self.armed = True

        result = None
        lap_time = t - self.lap_start
        if (self.armed and self.prev_s < 0.0 <= s
                and abs(d) < self.half_width
                and lap_time > self.min_lap_time):
            result = {
                'time': lap_time,
                'peak': self.peak,
                'lowest': 0.0 if math.isinf(self.lowest) else self.lowest,
            }
            self.lap_start = t
            self._reset_stats(speed)
            self.armed = False

        self.prev_s = s
        return result


class DisparityController(Node):
    DEFAULTS = {
        # --- multi-car additions ---
        'scan_topic': '/scan',
        'drive_topic': '/drive',
        'label': 'ego',
        # --- original parameters ---
        'max_speed': 14.0,
        'min_speed': 1.0,
        'max_steering': 0.42,
        'steer_gain': 0.9,
        'steer_alpha': 0.8,               # 1.0 = no smoothing
        'car_width': 0.30,
        'safety_margin': 0.10,
        'disparity_threshold': 0.5,
        'max_lidar_range': 12.0,          # m
        # --- speed planning ---
        'lat_accel': 8.0,
        'curv_alpha': 0.5,                # smoothing of curvature (1.0 = none)
        'front_decel': 8.0,
        'front_half_angle_deg': 6.0,
        'steer_speed_drop': 0.25,         # 0 = off; fraction of max_speed lost at full lock
        'fov_deg': 90.0,
        'gap_tolerance': 0.25,
        'decel': 10.0,
        'stop_dist': 0.35,
        'scan_timeout': 0.5,
        # --- lap timer ---
        'odom_topic': '/ego_racecar/odom',
        'target_laps': 10,
        'stop_after_laps': False,         # car keeps driving after the last lap
        'finish_line_half_width': 2.0,
        'arm_distance': 3.0,
        'min_lap_time': 3.0,
        'finish_brake_distance': 0.0,
        'finish_approach_speed': 2.0,
    }

    def __init__(self):
        super().__init__('disparity_controller')
        for k, v in self.DEFAULTS.items():
            self.declare_parameter(k, v)

        self.label = self.P('label')
        self.last_scan_time = None
        self.last_steering = 0.0
        self.kappa_f = 0.0

        self.lap_timer = LapTimer(
            self.P('finish_line_half_width'),
            self.P('arm_distance'),
            self.P('min_lap_time'),
        )
        self.laps = []
        self.best_time = float('inf')
        self.best_lap = 0
        self.done = False
        self.timing_over = False          # True after last lap: timing stops, car keeps driving
        self.finishing = False

        self.create_subscription(LaserScan, self.P('scan_topic'), self.scan_cb, 10)
        self.create_subscription(Odometry, self.P('odom_topic'), self.odom_cb, 10)
        self.drive_pub = self.create_publisher(AckermannDriveStamped,
                                               self.P('drive_topic'), 10)
        self.create_timer(0.05, self.watchdog)

        self.out('=' * 66)
        self.out(f" LAP TIMER | {self.label} | target: {self.P('target_laps')} laps | "
                 f"odom: {self.P('odom_topic')}")
        self.out(f" scan: {self.P('scan_topic')} | drive: {self.P('drive_topic')} | "
                 f"max_speed: {self.P('max_speed')}")
        self.out('=' * 66)

    def P(self, name):
        return self.get_parameter(name).value

    def out(self, text, bold=False):
        """Print text, one tagged line at a time, so 4 cars stay readable."""
        style = TIFFANY + (BOLD if bold else '')
        for line in text.split('\n'):
            print(f"{style}[{self.label}] {line}{RESET}", flush=True)

    # ------------------------------------------------------------------ lap timing
    def odom_cb(self, msg):
        if self.done or self.timing_over:
            return

        stamp = msg.header.stamp
        t = stamp.sec + stamp.nanosec * 1e-9
        if t == 0.0:
            t = self.get_clock().now().nanoseconds * 1e-9
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                         1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        tw = msg.twist.twist.linear
        speed = math.hypot(tw.x, tw.y)

        # Allow live tuning of timer parameters.
        lt = self.lap_timer
        lt.half_width = self.P('finish_line_half_width')
        lt.arm_distance = self.P('arm_distance')
        lt.min_lap_time = self.P('min_lap_time')

        # Optional final-lap slow-down approaching the finish line.
        brake_zone = self.P('finish_brake_distance')
        if (brake_zone > 0.0
                and len(self.laps) >= self.P('target_laps') - 1
                and lt.origin is not None and lt.armed):
            s, d = lt.line_coords(p.x, p.y)
            self.finishing = (-brake_zone <= s < 0.0
                              and abs(d) < self.P('finish_line_half_width'))
        else:
            self.finishing = False

        lap = lt.update(t, p.x, p.y, yaw, speed)
        if lap is not None:
            self.finishing = False
            self.report_lap(lap)

    def report_lap(self, lap):
        self.laps.append(lap)
        n = len(self.laps)
        prev_best = self.best_time
        is_best = lap['time'] < prev_best
        if is_best:
            self.best_time = lap['time']
            self.best_lap = n

        line = (f" Round {n:>2} | Lap Time {lap['time']:7.3f} s | "
                f"Top Speed {lap['peak']:5.2f} m/s | Min Speed {lap['lowest']:5.2f} m/s")
        if is_best:
            self.out(f"{line}  {STAR} BEST", bold=True)
        else:
            self.out(f"{line}  (+{lap['time'] - prev_best:.3f} s)")

        if n >= self.P('target_laps'):
            self.print_summary()
            self.finishing = False
            if self.P('stop_after_laps'):
                self.done = True
                self.publish_drive(0.0, 0.0)
            else:
                # Table stays frozen, timer is off, car keeps running.
                self.timing_over = True

    def print_summary(self):
        self.out('')
        self.out('=' * 66)
        self.out(f" SUMMARY - {len(self.laps)} LAPS")
        self.out('-' * 66)
        self.out(' Round | Lap Time (s) | Top Speed (m/s) | Min Speed (m/s)')
        self.out('-' * 66)
        for i, lap in enumerate(self.laps, start=1):
            row = (f" {i:>5} | {lap['time']:12.3f} | {lap['peak']:15.2f} | "
                   f"{lap['lowest']:15.2f}")
            if i == self.best_lap:
                self.out(f"{row}  {STAR}", bold=True)
            else:
                self.out(row)
        avg = sum(l['time'] for l in self.laps) / len(self.laps)
        self.out('-' * 66)
        self.out(f" Fastest Round : #{self.best_lap} - {self.best_time:.3f} s {STAR}")
        self.out(f" Mean Lap Time : {avg:.3f} s")
        self.out('=' * 66)

    # ------------------------------------------------------------------ driving
    def publish_drive(self, speed, steering):
        m = AckermannDriveStamped()
        m.header.stamp = self.get_clock().now().to_msg()
        m.drive.speed = float(speed)
        m.drive.steering_angle = float(steering)
        self.drive_pub.publish(m)

    def watchdog(self):
        if (self.done or self.last_scan_time is None
                or time.monotonic() - self.last_scan_time > self.P('scan_timeout')):
            self.publish_drive(0.0, 0.0)

    def scan_cb(self, scan):
        self.last_scan_time = time.monotonic()
        if self.done:
            self.publish_drive(0.0, 0.0)
            return

        n = len(scan.ranges)
        inc = scan.angle_increment
        if n < 10 or inc <= 0.0:
            self.publish_drive(0.0, 0.0)
            return

        P = self.P
        max_r = P('max_lidar_range')
        r = np.asarray(scan.ranges, dtype=np.float64)
        r = np.where(np.isfinite(r), r, max_r)
        r = np.clip(r, 0.0, max_r)
        angles = scan.angle_min + np.arange(n) * inc

        fov = math.radians(P('fov_deg'))
        idx = np.where(np.abs(angles) <= fov)[0]
        if len(idx) < 5:
            self.publish_drive(0.0, 0.0)
            return
        i0, i1 = int(idx[0]), int(idx[-1])

        # ---- Disparity extender ----
        half_w = P('car_width') / 2.0 + P('safety_margin')
        thr = P('disparity_threshold')
        proc = r.copy()
        diffs = np.abs(np.diff(r[i0:i1 + 1]))
        for k in np.where(diffs > thr)[0]:
            i = i0 + int(k)
            if r[i] < r[i + 1]:
                near = r[i]
                num = int(math.ceil(math.atan2(half_w, max(near, 0.05)) / inc))
                for j in range(i + 1, min(i1 + 1, i + 1 + num)):
                    proc[j] = min(proc[j], near)
            else:
                near = r[i + 1]
                num = int(math.ceil(math.atan2(half_w, max(near, 0.05)) / inc))
                for j in range(max(i0, i - num + 1), i + 1):
                    proc[j] = min(proc[j], near)

        # ---- Pick the centre of the farthest opening ----
        raw_seg = proc[i0:i1 + 1]
        seg = np.convolve(np.pad(raw_seg, 2, mode='edge'), np.ones(5) / 5.0, mode='valid')
        a = int(np.argmax(seg))
        good = seg >= seg[a] - P('gap_tolerance')
        lo = hi = a
        while lo > 0 and good[lo - 1]:
            lo -= 1
        while hi < len(seg) - 1 and good[hi + 1]:
            hi += 1
        target_angle = float(angles[i0 + (lo + hi) // 2])

        # ---- Steering ----
        ms = P('max_steering')
        raw = max(-ms, min(ms, P('steer_gain') * target_angle))
        al = P('steer_alpha')
        steering = al * raw + (1.0 - al) * self.last_steering
        self.last_steering = steering

        # ---- Speed planning ----
        free_dist = float(seg[a])
        stop_d = P('stop_dist')

        # 1) Cornering limit (pure-pursuit curvature)
        kappa = 2.0 * abs(math.sin(target_angle)) / max(free_dist, 0.5)
        ca = P('curv_alpha')
        self.kappa_f = ca * kappa + (1.0 - ca) * self.kappa_f
        v_lat = math.sqrt(P('lat_accel') / max(self.kappa_f, 1e-3))

        # 2) Braking limit toward the target
        v_brake = math.sqrt(max(0.0, 2.0 * P('decel') * (free_dist - stop_d)))

        # 3) Emergency net: wall directly ahead
        fa = math.radians(P('front_half_angle_deg'))
        fw = np.where(np.abs(angles) <= fa)[0]
        front = float(np.min(r[fw])) if len(fw) else free_dist
        v_front = math.sqrt(max(0.0, 2.0 * P('front_decel') * (front - stop_d)))

        # 4) Mild cap with large steering angle (reduces understeer/slip)
        drop = P('steer_speed_drop')
        v_steer = P('max_speed') * (1.0 - drop * min(1.0, abs(steering) / ms))

        speed = min(P('max_speed'), v_lat, v_brake, v_front, v_steer)

        # Minimum-speed floor: never override a safety limit that is lower.
        min_speed = P('min_speed')
        if min(v_lat, v_brake, v_front, v_steer) >= min_speed:
            speed = max(min_speed, speed)

        if self.finishing:
            speed = min(speed, P('finish_approach_speed'))

        self.publish_drive(speed, steering)


def main(args=None):
    rclpy.init(args=args)
    node = DisparityController()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        try:
            node.publish_drive(0.0, 0.0)
        except Exception:
            pass
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
