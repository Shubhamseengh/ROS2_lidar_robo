#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from geometry_msgs.msg import TransformStamped
from tf2_ros import TransformBroadcaster

class FakeOdom(Node):
    def __init__(self):
        super().__init__('fake_odom')
        self.broadcaster = TransformBroadcaster(self)
        self.pub = self.create_publisher(Odometry, '/odom', 10)
        self.timer = self.create_timer(0.05, self.publish)  # 20Hz
        self.get_logger().info("Fake odometry publisher started")

    def publish(self):
        now = self.get_clock().now().to_msg()

        # Publish TF: odom ? base_footprint (identity, robot at origin)
        t = TransformStamped()
        t.header.stamp = now
        t.header.frame_id = 'odom'
        t.child_frame_id = 'base_footprint'
        t.transform.translation.x = 0.0
        t.transform.translation.y = 0.0
        t.transform.translation.z = 0.0
        t.transform.rotation.x = 0.0
        t.transform.rotation.y = 0.0
        t.transform.rotation.z = 0.0
        t.transform.rotation.w = 1.0
        self.broadcaster.sendTransform(t)

        # Publish /odom topic (required by SLAM toolbox)
        odom = Odometry()
        odom.header.stamp = now
        odom.header.frame_id = 'odom'
        odom.child_frame_id = 'base_footprint'
        odom.pose.pose.orientation.w = 1.0
        self.pub.publish(odom)

def main():
    rclpy.init()
    node = FakeOdom()
    rclpy.spin(node)

if __name__ == '__main__':
    main()
