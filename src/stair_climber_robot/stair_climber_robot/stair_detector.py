#!/usr/bin/env python3
"""
Stair Detector — publishes stair status info to /stair_status topic.
Useful for monitoring and debugging from rqt or terminal.
"""
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Imu
from nav_msgs.msg import Odometry
from std_msgs.msg import String
import math


def q2euler(q):
    sinr = 2.0*(q.w*q.x + q.y*q.z)
    cosr = 1.0 - 2.0*(q.x*q.x + q.y*q.y)
    roll = math.atan2(sinr, cosr)
    sinp = 2.0*(q.w*q.y - q.z*q.x)
    sinp = max(-1.0, min(1.0, sinp))
    pitch = math.asin(sinp)
    return roll, pitch


class StairDetector(Node):
    def __init__(self):
        super().__init__('stair_detector')
        sqos = QoSProfile(reliability=ReliabilityPolicy.BEST_EFFORT,
                          history=HistoryPolicy.KEEP_LAST, depth=5)
        self.imu_sub  = self.create_subscription(Imu,'/imu',self.imu_cb,sqos)
        self.odom_sub = self.create_subscription(Odometry,'/odom',self.odom_cb,10)
        self.pub      = self.create_publisher(String,'/stair_status',10)
        self.pitch = 0.0; self.x = 0.0; self.z = 0.0
        self.step_count = 0; self.on_stair = False
        self.create_timer(0.2, self.publish_status)

    def imu_cb(self, msg):
        _, self.pitch = q2euler(msg.orientation)

    def odom_cb(self, msg):
        self.x = msg.pose.pose.position.x
        self.z = msg.pose.pose.position.z
        if abs(self.pitch) > 0.15 and not self.on_stair:
            self.on_stair = True
            self.step_count += 1
        elif abs(self.pitch) < 0.04:
            self.on_stair = False

    def publish_status(self):
        s = String()
        s.data = (f"x={self.x:.2f}m | pitch={math.degrees(self.pitch):.1f}deg "
                  f"| steps_detected={self.step_count} | on_stair={self.on_stair}")
        self.pub.publish(s)
        self.get_logger().info(s.data)


def main(args=None):
    rclpy.init(args=args)
    node = StairDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
