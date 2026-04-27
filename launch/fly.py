import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState, Imu
from geometry_msgs.msg import Vector3
import math

class DroneFlyer(Node):
    def __init__(self):
        super().__init__('drone_flyer')
        
        # Publisher
        self.js_pub = self.create_publisher(JointState, '/joint_states', 10)
        self.imu_pub = self.create_publisher(Imu, '/imu', 10)
        
        # PID variables
        self.target_altitude = 3.0
        self.altitude = 0.0
        self.prev_error = 0.0
        self.integral = 0.0
        self.Kp = 0.5
        self.Ki = 0.01
        self.Kd = 0.1
        
        # Propeller angle
        self.angle = 0.0
        
        self.timer = self.create_timer(0.05, self.update)

    def pid(self):
        error = self.target_altitude - self.altitude
        self.integral += error * 0.05
        derivative = (error - self.prev_error) / 0.05
        output = self.Kp * error + self.Ki * self.integral + self.Kd * derivative
        self.prev_error = error
        return output

    def update(self):
        # PID correction
        correction = self.pid()
        self.altitude += correction * 0.05
        self.altitude = max(0.0, min(self.altitude, self.target_altitude))

        # Propeller rotation
        self.angle += 0.5
        if self.angle > 2 * math.pi:
            self.angle -= 2 * math.pi

        # Joint states
        js = JointState()
        js.header.stamp = self.get_clock().now().to_msg()
        js.name = ['prop1_joint', 'prop2_joint', 'prop3_joint', 'prop4_joint', 'base_joint']
        js.position = [
            self.angle,
            -self.angle,
            -self.angle,
            self.angle,
            self.altitude
        ]
        self.js_pub.publish(js)

        # IMU data
        imu = Imu()
        imu.header.stamp = self.get_clock().now().to_msg()
        imu.header.frame_id = 'imu_link'
        imu.linear_acceleration.z = correction
        self.imu_pub.publish(imu)

def main():
    rclpy.init()
    node = DroneFlyer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        js = JointState()
        js.header.stamp = node.get_clock().now().to_msg()
        js.name = ['prop1_joint', 'prop2_joint', 'prop3_joint', 'prop4_joint', 'base_joint']
        js.position = [0.0, 0.0, 0.0, 0.0, node.altitude]
        node.js_pub.publish(js)
    finally:
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
