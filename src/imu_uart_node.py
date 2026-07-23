import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Imu
import serial
import time
import adafruit_bno08x
from adafruit_bno08x import (
    BNO_REPORT_ACCELEROMETER,
    BNO_REPORT_GYROSCOPE,
    BNO_REPORT_ROTATION_VECTOR,
)
from adafruit_bno08x.uart import BNO08X_UART


class IMUNode(Node):
    def __init__(self):
        super().__init__('imu_uart_node')

        self.pub = self.create_publisher(Imu, '/imu/data', 10)
        self.bno = None
        self.ser = None
        self.error_count = 0

        self._init_sensor()

        # 100ms = 10Hz — safe for UART SHTP protocol
        self.timer = self.create_timer(0.1, self.read_imu)

    def _init_sensor(self):
        try:
            if self.ser and self.ser.is_open:
                self.ser.close()
                time.sleep(0.5)
            self.ser = serial.Serial(
                '/dev/ttyAMA0',
                3000000,
                timeout=2          # longer timeout for full packet
            )
            time.sleep(0.5)        # let sensor boot

            self.bno = BNO08X_UART(self.ser)
            time.sleep(0.2)

            self.bno.enable_feature(BNO_REPORT_ROTATION_VECTOR)
            time.sleep(0.1)
            self.bno.enable_feature(BNO_REPORT_ACCELEROMETER)
            time.sleep(0.1)
            self.bno.enable_feature(BNO_REPORT_GYROSCOPE)
            time.sleep(0.1)

            self.error_count = 0
            self.get_logger().info("✅ BNO08x initialized on /dev/ttyAMA0")

        except Exception as e:
            self.get_logger().error(f"❌ Init failed: {e}")

    def read_imu(self):
        try:
            msg = Imu()
            msg.header.stamp = self.get_clock().now().to_msg()
            msg.header.frame_id = "imu_link"

            # Quaternion
            quat = self.bno.quaternion
           if quat is not None:
                i, j, k, w = quat
                if abs(i) <= 1.0 and abs(j) <= 1.0 and abs(k) <= 1.0:
                    msg.orientation.x = float(i)
                    msg.orientation.y = float(j)
                    msg.orientation.z = float(k)
                    msg.orientation.w = float(w)

            # Accelerometer
            accel = self.bno.acceleration
            if accel is not None:
                msg.linear_acceleration.x = float(accel[0])
                msg.linear_acceleration.y = float(accel[1])
                msg.linear_acceleration.z = float(accel[2])

            # Gyroscope
            gyro = self.bno.gyro
            if gyro is not None:
                msg.angular_velocity.x = float(gyro[0])
                msg.angular_velocity.y = float(gyro[1])
                msg.angular_velocity.z = float(gyro[2])

            msg.orientation_covariance[0] = -1.0
            msg.angular_velocity_covariance[0] = -1.0
            msg.linear_acceleration_covariance[0] = -1.0

            self.pub.publish(msg)
            self.error_count = 0  # reset on success

        except Exception as e:
            self.error_count += 1
            self.get_logger().warn(f"Read error ({self.error_count}): {e}")
            # Auto-reinitialize after 5 consecutive errors
            if self.error_count >= 5:
                self.get_logger().warn("Too many errors — reinitializing sensor...")
                time.sleep(1.0)
                self._init_sensor()

    def destroy_node(self):
        if self.ser and self.ser.is_open:
            self.ser.close()
        super().destroy_node()


def main():
    rclpy.init()
    node = IMUNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node.get_logger().info("Shutting down...")
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()