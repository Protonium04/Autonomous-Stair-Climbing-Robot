#!/usr/bin/env python3
"""
stair_climber.py
Path: stair_ws/src/stair_climber_robot/stair_climber_robot/stair_climber.py

FIXES in this version:
 1. TARGET_X = 3.8  (was 4.5 -> robot drove off the edge of top_landing which ends at x=4.48)
 2. Dynamic PUSH_DURATION per step so stair_7 (36 deg) gets enough push
 3. PUSH_SPEED scales with pitch angle for steeper stairs
 4. LANDING settle counter — needs 6 flat ticks before committing to LANDING
 5. Secondary pitch trigger in APPROACH in case LiDAR is noisy
 6. TARGET_X checked at top of every loop tick (not just some states)
 7. LANDING stall detector with boost pulse
"""

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu, LaserScan
import math
from enum import Enum, auto


class State(Enum):
    APPROACH  = auto()
    CLIMBING  = auto()
    STEP_PUSH = auto()
    LANDING   = auto()
    DONE      = auto()


def q2euler(q):
    sinr = 2 * (q.w * q.x + q.y * q.z)
    cosr = 1 - 2 * (q.x ** 2 + q.y ** 2)
    roll = math.atan2(sinr, cosr)
    sinp = 2 * (q.w * q.y - q.z * q.x)
    sinp = max(-1.0, min(1.0, sinp))
    pitch = math.asin(sinp)
    siny = 2 * (q.w * q.z + q.x * q.y)
    cosy = 1 - 2 * (q.y ** 2 + q.z ** 2)
    yaw = math.atan2(siny, cosy)
    return roll, pitch, yaw


class StairClimber(Node):
    def __init__(self):
        super().__init__('stair_climber')
        best_effort = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST, depth=10)

        self.cmd_pub  = self.create_publisher(Twist, '/cmd_vel', 10)
        self.imu_sub  = self.create_subscription(Imu,       '/imu',  self.imu_cb,  best_effort)
        self.odom_sub = self.create_subscription(Odometry,  '/odom', self.odom_cb, 10)
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_cb, best_effort)

        self.state      = State.APPROACH
        self.pitch      = 0.0
        self.yaw        = 0.0
        self.odom_x     = 0.0
        self.front_dist = 10.0
        self.step_count = 0
        self.last_pitch = 0.0
        self.push_start = None
        self.push_duration_active = 0.7
        self.imu_ok     = False

        self._flat_count      = 0
        self._flat_count_need = 6       # 6 × 0.05 s = 0.3 s of stable flat pitch
        self._landing_odom_start = None

        # ── Tuning ──────────────────────────────────────────────────────────
        self.APPROACH_SPEED     = 0.5
        self.CLIMB_SPEED        = 0.45
        self.PUSH_SPEED_BASE    = 0.70
        self.PUSH_SPEED_MAX     = 0.90
        self.PUSH_DURATION_BASE = 0.70
        self.STAIR_DETECT_DIST  = 0.60
        self.PITCH_CLIMB_THRESH = 0.05
        self.PITCH_STEP_THRESH  = 0.12
        self.PITCH_FLAT_THRESH  = 0.04
        self.PITCH_DELTA_THRESH = 0.04
        self.LANDING_SPEED      = 0.45

        # FIX #1 — top_landing: x=2.48 to x=4.48. Stop at 3.8 (safe center).
        self.TARGET_X = 3.8

        self.timer = self.create_timer(0.05, self.loop)
        self.get_logger().info('Stair climber ready — waiting for sensors...')

    def imu_cb(self, msg):
        _, self.pitch, self.yaw = q2euler(msg.orientation)
        self.imu_ok = True

    def odom_cb(self, msg):
        self.odom_x = msg.pose.pose.position.x

    def scan_cb(self, msg):
        n   = len(msg.ranges)
        mid = n // 2
        w   = max(1, int(math.radians(8) / abs(msg.angle_increment)))
        seg = msg.ranges[max(0, mid - w): mid + w + 1]
        valid = [r for r in seg if msg.range_min < r < msg.range_max]
        self.front_dist = min(valid) if valid else msg.range_max

    def pub(self, lin, ang=0.0):
        t = Twist()
        t.linear.x  = float(lin)
        t.angular.z = float(ang)
        self.cmd_pub.publish(t)

    def stop(self):
        self.pub(0.0)

    def set_state(self, s):
        if s != self.state:
            self.get_logger().info(
                f'{self.state.name} -> {s.name}  '
                f'pitch={math.degrees(self.pitch):.1f}deg  '
                f'front={self.front_dist:.2f}m  x={self.odom_x:.2f}m')
            self.state = s

    def _compute_push_params(self):
        """Scale push speed and duration to the current step steepness."""
        pitch_abs = abs(self.pitch)
        pitch_scale = 1.0 + (pitch_abs / math.radians(35.0)) * 0.4
        speed = min(self.PUSH_SPEED_BASE * pitch_scale, self.PUSH_SPEED_MAX)
        clearance = 0.35 + pitch_abs * 0.3   # half chassis + margin, grows with pitch
        duration  = max(self.PUSH_DURATION_BASE, clearance / speed)
        duration  = min(duration, 2.0)
        return speed, duration

    def loop(self):
        # FIX #6 — check goal at very top of every tick
        if self.odom_x >= self.TARGET_X:
            if self.state != State.DONE:
                self.get_logger().info(
                    f'REACHED TOP LANDING SAFELY! Steps climbed: {self.step_count}')
                self.stop()
                self.set_state(State.DONE)
            return

        if self.state == State.DONE:
            self.stop()
            return

        if self.state == State.APPROACH:
            corr = max(-0.4, min(0.4, -self.yaw * 1.0))
            lidar_triggered = self.front_dist < self.STAIR_DETECT_DIST
            pitch_triggered = self.pitch > self.PITCH_STEP_THRESH   # FIX #5
            if lidar_triggered or pitch_triggered:
                self._flat_count = 0
                self.set_state(State.CLIMBING)
            else:
                self.pub(self.APPROACH_SPEED, corr)

        elif self.state == State.CLIMBING:
            delta = self.pitch - self.last_pitch
            self.last_pitch = self.pitch
            new_step = (self.pitch > self.PITCH_STEP_THRESH) or (delta > self.PITCH_DELTA_THRESH)

            if new_step:
                self.step_count += 1
                self.get_logger().info(
                    f'Step {self.step_count}! pitch={math.degrees(self.pitch):.1f}deg')
                push_speed, push_dur = self._compute_push_params()   # FIX #2 & #3
                self._push_speed_current  = push_speed
                self.push_duration_active = push_dur
                self.get_logger().info(f'  Push: speed={push_speed:.2f}  dur={push_dur:.2f}s')
                self.push_start = self.get_clock().now().nanoseconds * 1e-9
                self._flat_count = 0
                self.set_state(State.STEP_PUSH)

            elif abs(self.pitch) < self.PITCH_FLAT_THRESH and self.step_count > 0:
                self._flat_count += 1
                if self._flat_count >= self._flat_count_need:   # FIX #4
                    self._landing_odom_start = self.odom_x
                    self.set_state(State.LANDING)
                else:
                    self.pub(self.CLIMB_SPEED * 0.8)
            else:
                self._flat_count = 0
                factor = max(0.6, 1.0 - abs(self.pitch) * 1.5)
                self.pub(self.CLIMB_SPEED * factor)

        elif self.state == State.STEP_PUSH:
            now     = self.get_clock().now().nanoseconds * 1e-9
            elapsed = now - (self.push_start or now)
            if elapsed < self.push_duration_active:
                self.pub(getattr(self, '_push_speed_current', self.PUSH_SPEED_BASE))
            else:
                self._flat_count = 0
                self.set_state(State.CLIMBING)

        elif self.state == State.LANDING:
            if abs(self.pitch) > self.PITCH_CLIMB_THRESH:
                self._flat_count = 0
                self.set_state(State.CLIMBING)
            else:
                self.pub(self.LANDING_SPEED)
                # FIX #7 — stall detection
                if self._landing_odom_start is not None:
                    now_t = self.get_clock().now().nanoseconds * 1e-9
                    if hasattr(self, '_landing_start_time'):
                        if (now_t - self._landing_start_time) > 3.0 and \
                                (self.odom_x - self._landing_odom_start) < 0.1:
                            self.get_logger().warn('Landing stall — boosting!')
                            self.pub(self.PUSH_SPEED_MAX)
                            self._landing_start_time = now_t
                            self._landing_odom_start = self.odom_x
                    else:
                        self._landing_start_time = now_t


def main(args=None):
    rclpy.init(args=args)
    node = StairClimber()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.stop()
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
