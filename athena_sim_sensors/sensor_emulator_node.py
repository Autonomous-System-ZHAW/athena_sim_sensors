"""
Sensor emulator node: replaces the vesc_driver in the simulation.

Subscribes
  /sim/odom                     nav_msgs/Odometry   exact state from Isaac (twist.linear.x = forward speed)
  /sim/imu/raw                  sensor_msgs/Imu     exact IMU from Isaac (rad/s, m/s^2)
  /commands/servo/position      std_msgs/Float64    servo command from ackermann_to_vesc
Publishes (same topics, types and units as the vesc_driver on the real car)
  /sensors/core                     vesc_msgs/VescStateStamped  state.speed in ERPM
  /sensors/imu/raw                  sensor_msgs/Imu             deg/s, g
  /sensors/servo_position_command   std_msgs/Float64            echo of the servo command

/sensors/core is published by a timer at `rate_hz` (real car: 50 Hz) with the latest exact speed.
/sensors/imu/raw is published immediately for every /sim/imu/raw message, with the stamp of that
message: a timer at 50 Hz on the 60 Hz sim clock waited up to one extra tick (measured +18 ms).
The servo command is echoed immediately, like the vesc_driver does.
Until the first servo command arrives, the timer reports `initial_servo_position`, like the
vesc_driver at startup; otherwise vesc_to_odom publishes no wheel odometry.
The computation is in `sensor_emulator.py`.
"""

from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import Float64
from vesc_msgs.msg import VescStateStamped

from athena_sim_sensors.sensor_emulator import ImuModel, VescModel


class SensorEmulatorNode(Node):
    """Exact simulation state in, VESC-like sensor messages out."""

    def __init__(self):
        super().__init__("sensor_emulator")
        # topics
        sim_odom_topic = self.declare_parameter("sim_odom_topic", "/sim/odom").value
        sim_imu_topic = self.declare_parameter("sim_imu_topic", "/sim/imu/raw").value
        rate_hz = float(self.declare_parameter("rate_hz", 50.0).value)
        self.imu_frame_id = str(self.declare_parameter("imu_frame_id", "").value)
        seed = int(self.declare_parameter("seed", -1).value)
        seed = None if seed < 0 else seed

        # servo position reported until the first command arrives (centre = 0.5)
        self.servo_received = False
        self.initial_servo_position = float(
            self.declare_parameter("initial_servo_position", 0.5).value
        )

        # VESC speed telemetry
        self.vesc = VescModel(
            erpm_per_mps=float(self.declare_parameter("erpm_per_mps", 3930.0).value),
            erpm_noise_std=float(self.declare_parameter("erpm_noise_std", 0.0).value),
            standstill_speed=float(
                self.declare_parameter("standstill_speed", 0.01).value
            ),
            voltage=float(self.declare_parameter("voltage", 8.2).value),
            seed=seed,
        )
        # VESC IMU
        self.imu = ImuModel(
            gyro_sign=tuple(
                float(v)
                for v in self.declare_parameter("gyro_sign", [1.0, 1.0, 1.0]).value
            ),
            gyro_bias_deg_s=tuple(
                float(v)
                for v in self.declare_parameter(
                    "gyro_bias_deg_s", [0.0, 0.0, -0.03]
                ).value
            ),
            gyro_noise_std_deg_s=float(
                self.declare_parameter("gyro_noise_std_deg_s", 0.07).value
            ),
            accel_in_g=bool(self.declare_parameter("accel_in_g", True).value),
            seed=None if seed is None else seed + 1,
        )

        self.speed = None  # latest forward speed [m/s]

        self.core_pub = self.create_publisher(VescStateStamped, "/sensors/core", 10)
        self.imu_pub = self.create_publisher(Imu, "/sensors/imu/raw", 10)
        self.servo_pub = self.create_publisher(
            Float64, "/sensors/servo_position_command", 10
        )

        self.create_subscription(
            Odometry, sim_odom_topic, self.on_sim_odom, qos_profile_sensor_data
        )
        self.create_subscription(
            Imu, sim_imu_topic, self.on_sim_imu, qos_profile_sensor_data
        )
        self.create_subscription(
            Float64, "/commands/servo/position", self.on_servo_command, 10
        )
        self.create_timer(1.0 / rate_hz, self.on_timer)

        self.get_logger().info(
            f"sensor_emulator started: {sim_odom_topic} -> /sensors/core at {rate_hz:g} Hz, "
            f"{sim_imu_topic} -> /sensors/imu/raw per message; {self.vesc}; {self.imu}"
        )

    def on_sim_odom(self, msg: Odometry):
        self.speed = msg.twist.twist.linear.x

    def on_sim_imu(self, msg: Imu):
        # publish every Isaac IMU sample immediately, stamped with its physics step
        raw = Imu()
        raw.header.stamp = msg.header.stamp
        raw.header.frame_id = self.imu_frame_id
        raw.orientation = msg.orientation
        rate = msg.angular_velocity
        x, y, z = self.imu.angular_velocity((rate.x, rate.y, rate.z))
        raw.angular_velocity.x, raw.angular_velocity.y, raw.angular_velocity.z = (
            x,
            y,
            z,
        )
        accel = msg.linear_acceleration
        ax, ay, az = self.imu.linear_acceleration((accel.x, accel.y, accel.z))
        (
            raw.linear_acceleration.x,
            raw.linear_acceleration.y,
            raw.linear_acceleration.z,
        ) = (ax, ay, az)
        self.imu_pub.publish(raw)

    def on_servo_command(self, msg: Float64):
        # the vesc_driver echoes every servo command it sends to the hardware
        self.servo_received = True
        self.servo_pub.publish(Float64(data=msg.data))

    def on_timer(self):
        stamp = self.get_clock().now().to_msg()

        # like the vesc_driver at startup: report the initial servo position until the first
        # command arrives, otherwise vesc_to_odom publishes no wheel odometry
        if not self.servo_received:
            self.servo_pub.publish(Float64(data=self.initial_servo_position))

        if self.speed is not None:
            core = VescStateStamped()
            core.header.stamp = stamp
            core.state.speed = self.vesc.erpm(self.speed)
            core.state.voltage_input = self.vesc.voltage
            self.core_pub.publish(core)


def main(args=None):
    rclpy.init(args=args)
    node = SensorEmulatorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
