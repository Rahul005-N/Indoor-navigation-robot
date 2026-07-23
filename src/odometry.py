import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from sensor_msgs.msg import Imu
import serial
import math

class OdomNode(Node):
    def __init__(self):
        super().__init__('odom_node')

        self.ser = serial.Serial('/dev/ttyUSB0', 115200, timeout=1)

        self.imu_sub = self.create_subscription(Imu, '/imu/data', self.imu_callback, 10)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)

        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0
        self.prev_count = 0

        self.timer = self.create_timer(0.05, self.update)

    def imu_callback(self, msg):
        q = msg.orientation
        siny = 2 * (q.w * q.z + q.x * q.y)
        cosy = 1 - 2 * (q.y*q.y + q.z*q.z)
        self.theta = math.atan2(siny, cosy)

    def update(self):
        line = self.ser.readline().decode().strip()

        if line.startswith("E:"):
            count = int(line[2:])
            delta = count - self.prev_count
            self.prev_count = count

            distance = delta * 0.005  # TUNE THIS

            self.x += distance * math.cos(self.theta)
            self.y += distance * math.sin(self.theta)

            odom = Odometry()
            odom.header.stamp = self.get_clock().now().to_msg()
            odom.header.frame_id = "odom"

            odom.pose.pose.position.x = self.x
            odom.pose.pose.position.y = self.y

            odom.pose.pose.orientation.z = math.sin(self.theta/2)
            odom.pose.pose.orientation.w = math.cos(self.theta/2)

            self.odom_pub.publish(odom)

def main():
    rclpy.init()
    node = OdomNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()