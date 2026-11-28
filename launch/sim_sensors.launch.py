"""
Sensor chain of the real car for the simulation.

Starts the sensor emulator (instead of the vesc_driver) and the unchanged nodes of the real car:
  ackermann_to_vesc_node   /ackermann_cmd -> /commands/servo/position, /commands/motor/speed
  sensor_emulator          /sim/odom, /sim/imu/raw -> /sensors/core, /sensors/imu/raw,
                           /commands/servo/position -> /sensors/servo_position_command
  vesc_to_odom_node        /sensors/core (+ servo) -> /odom (wheel odometry)

Usage:
  ros2 launch athena_sim_sensors sim_sensors.launch.py
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    use_sim_time = LaunchConfiguration("use_sim_time")
    sensors_config = LaunchConfiguration("sensors_config")
    vesc_config = LaunchConfiguration("vesc_config")

    default_sensors_config = PathJoinSubstitution(
        [FindPackageShare("athena_sim_sensors"), "config", "athena_sim_sensors.yaml"]
    )
    default_vesc_config = PathJoinSubstitution(
        [FindPackageShare("athena_sim_sensors"), "config", "vesc_athena.yaml"]
    )

    return LaunchDescription(
        [
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            DeclareLaunchArgument(
                "sensors_config", default_value=default_sensors_config
            ),
            DeclareLaunchArgument("vesc_config", default_value=default_vesc_config),
            Node(
                package="athena_sim_sensors",
                executable="sensor_emulator_node",
                name="sensor_emulator",
                output="screen",
                parameters=[sensors_config, {"use_sim_time": use_sim_time}],
            ),
            Node(
                package="vesc_ackermann",
                executable="ackermann_to_vesc_node",
                name="ackermann_to_vesc_node",
                output="screen",
                parameters=[vesc_config, {"use_sim_time": use_sim_time}],
            ),
            Node(
                package="vesc_ackermann",
                executable="vesc_to_odom_node",
                name="vesc_to_odom_node",
                output="screen",
                parameters=[vesc_config, {"use_sim_time": use_sim_time}],
            ),
        ]
    )
