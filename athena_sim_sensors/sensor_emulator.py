"""
Sensor emulator: turns the exact simulation state into what the real sensors report.

Real car:    VESC hardware -> vesc_driver -> /sensors/core (ERPM), /sensors/imu/raw (deg/s, g)
Simulation:  Isaac -> /sim/odom, /sim/imu/raw -> this emulator -> the same topics and units

Pure computation without ROS, so it can be tested on its own. The ROS wiring is in
`sensor_emulator_node.py`.

Values measured on the real car (bag real_mpc_athena_kurs, 2026-11-24):
* ERPM / Vicon speed = 3932 -> the true gain is ~3930 ERPM per m/s
  (ackermann_to_vesc and vesc_to_odom use 3793; inputs_node corrects with 0.9651)
* IMU yaw rate: deg/s, sign +1 (left turn positive), 50 Hz
* IMU at standstill: bias -0.03 deg/s, noise std 0.07 deg/s
* IMU acceleration in g (z ~ 1.0 at rest)
* ERPM is exactly 0 at standstill
"""

from dataclasses import dataclass, field
import math
import random

STANDARD_GRAVITY = 9.80665  # m/s^2 per g


@dataclass
class VescModel:
    """Speed telemetry of the VESC (state.speed in ERPM)."""

    erpm_per_mps: float = 3930.0  # true ERPM per m/s of the real car
    erpm_noise_std: float = 0.0  # ERPM, gaussian noise while moving (0 = off)
    standstill_speed: float = 0.01  # m/s, below this the VESC reports exactly 0 ERPM
    voltage: float = 8.2  # V, reported input voltage (2S battery)
    seed: int | None = None  # random seed (None = random)

    _rng: random.Random = field(init=False, repr=False)

    def __post_init__(self):
        if (
            self.erpm_per_mps <= 0.0
            or self.erpm_noise_std < 0.0
            or self.standstill_speed < 0.0
        ):
            raise ValueError(
                "erpm_per_mps must be > 0, erpm_noise_std and standstill_speed >= 0"
            )
        self._rng = random.Random(self.seed)

    def erpm(self, speed: float) -> float:
        """Electrical RPM the VESC reports for the forward speed `speed` [m/s]."""
        if abs(speed) < self.standstill_speed:
            return 0.0
        value = speed * self.erpm_per_mps
        if self.erpm_noise_std > 0.0:
            value += self._rng.gauss(0.0, self.erpm_noise_std)
        return float(round(value))


@dataclass
class ImuModel:
    """IMU of the VESC: angular velocity in deg/s, acceleration in g."""

    gyro_sign: tuple = (1.0, 1.0, 1.0)  # sign per axis (mounting of the VESC)
    gyro_bias_deg_s: tuple = (0.0, 0.0, -0.03)  # constant bias per axis [deg/s]
    gyro_noise_std_deg_s: float = 0.07  # gaussian noise per sample [deg/s]
    accel_in_g: bool = True  # True: acceleration in g like the VESC
    seed: int | None = None  # random seed (None = random)

    _rng: random.Random = field(init=False, repr=False)

    def __post_init__(self):
        if len(self.gyro_sign) != 3 or len(self.gyro_bias_deg_s) != 3:
            raise ValueError(
                "gyro_sign and gyro_bias_deg_s need three values (x, y, z)"
            )
        if self.gyro_noise_std_deg_s < 0.0:
            raise ValueError("gyro_noise_std_deg_s must be >= 0")
        self._rng = random.Random(self.seed)

    def angular_velocity(self, rate_rad_s: tuple) -> tuple:
        """Angular velocity (x, y, z) as the VESC reports it [deg/s] from the exact rate [rad/s]."""
        result = []
        for axis in range(3):
            value = (
                self.gyro_sign[axis] * math.degrees(rate_rad_s[axis])
                + self.gyro_bias_deg_s[axis]
            )
            if self.gyro_noise_std_deg_s > 0.0:
                value += self._rng.gauss(0.0, self.gyro_noise_std_deg_s)
            result.append(value)
        return tuple(result)

    def linear_acceleration(self, accel_m_s2: tuple) -> tuple:
        """Linear acceleration (x, y, z) in the unit of the VESC from the exact value [m/s^2]."""
        if not self.accel_in_g:
            return tuple(accel_m_s2)
        return tuple(value / STANDARD_GRAVITY for value in accel_m_s2)
