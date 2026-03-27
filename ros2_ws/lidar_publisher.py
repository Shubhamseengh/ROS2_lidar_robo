import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
import serial
import time
import math

LIDAR_PORT = "/dev/lidar"
BAUD = 115200

# Fixed grid: 1 reading every 0.5 degrees = 720 readings covering 0 to 360
NUM_READINGS = 720
ANGLE_INCREMENT = 2.0 * math.pi / NUM_READINGS

class LidarPublisher(Node):
    def __init__(self):
        super().__init__('lidar_publisher')
        self.pub = self.create_publisher(LaserScan, '/scan', 10)
        self.lidar = serial.Serial(LIDAR_PORT, BAUD, timeout=1)
        self.timer = self.create_timer(0.1, self.publish_scan)
        self.get_logger().info("LiDAR publisher started!")

    def get_scan(self):
        points = {}
        scan_start = time.time()
        while time.time() - scan_start < 0.5:
            b = self.lidar.read(1)
            if b != b'\xaa':
                continue
            if self.lidar.read(1) != b'\x55':
                continue
            header = self.lidar.read(8)
            if len(header) < 8:
                continue
            sample_count = header[1]
            start_angle = ((header[2] | (header[3] << 8)) >> 1) / 64.0
            end_angle   = ((header[4] | (header[5] << 8)) >> 1) / 64.0
            raw = self.lidar.read(sample_count * 2)
            if len(raw) < sample_count * 2:
                continue
            step = (end_angle - start_angle) / max(sample_count - 1, 1)
            for i in range(sample_count):
                dist  = (raw[i*2] | (raw[i*2+1] << 8)) / 4000.0
                angle = start_angle + i * step
                if dist > 0.05:
                    points[angle] = dist
            if end_angle >= 358:
                break
        return points

    def publish_scan(self):
        points = self.get_scan()
        if not points:
            return

        ranges = [float('inf')] * NUM_READINGS
        for angle_deg, dist in points.items():
            angle_deg = angle_deg % 360.0
            idx = int(round(angle_deg / 360.0 * NUM_READINGS)) % NUM_READINGS
            if dist < ranges[idx]:
                ranges[idx] = dist

        msg = LaserScan()
        msg.header.stamp    = self.get_clock().now().to_msg()
        msg.header.frame_id = 'laser'
        msg.angle_min       = 0.0
        msg.angle_max       = 2.0 * math.pi
        msg.angle_increment = ANGLE_INCREMENT
        msg.range_min       = 0.05
        msg.range_max       = 12.0
        msg.ranges          = ranges
        self.pub.publish(msg)
        self.get_logger().info(f"Published {NUM_READINGS} point scan")

def main():
    rclpy.init()
    node = LidarPublisher()
    rclpy.spin(node)

if __name__ == '__main__':
    main()
EOF
