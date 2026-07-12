import sys
import math
from dataclasses import dataclass

import serial
import numpy as np

from PyQt5 import QtWidgets, QtCore
import pyqtgraph.opengl as gl


# =========================================================
# SERIAL / GUI CONFIG
# =========================================================

SERIAL_PORT = "COM3"
BAUD_RATE = 115200

GUI_UPDATE_INTERVAL_MS = 20

THIGH_LENGTH_M = 0.45
SHANK_LENGTH_M = 0.45

STATUS_VALID_SAMPLE = 1


# =========================================================
# MODULE GEOMETRY CONFIG
# =========================================================

ROTATION_AXIS = "y"       # options: "x", "y", "z"

# Kept for sagittal projection / compatibility with previous code.
GYRO_RATE_SIGN = 1.0

ACC_AXIS_1_SIGN = -1.0
ACC_AXIS_2_SIGN = 1.0

RELATIVE_ANGLE_SIGN = -1.0

# Full 3D gyro signs.
# If one rotation direction appears inverted, change the relevant sign.
GYRO_X_SIGN = 1.0
GYRO_Y_SIGN = -1.0
GYRO_Z_SIGN = 1.0

# Full 3D accelerometer signs.
# If the whole 3D model is upside down or mirrored, these are the first signs to test.
ACC_X_SIGN = 1.0
ACC_Y_SIGN = -1.0
ACC_Z_SIGN = 1.0

# Defines how the accelerometer vector is interpreted as gravity direction.
# If the 3D model behaves inverted, change this to -1.0.
ACC_GRAVITY_SIGN = 1.0

# World reference.
# Z positive is visually upward in the OpenGL scene.
WORLD_GRAVITY_VECTOR = np.array([0.0, 0.0, -1.0], dtype=float)

# Segment anatomical axis in each IMU local frame.
# This assumes that local -Z points along the limb segment.
# If the segment appears rotated by 90 degrees, this vector must be changed.
SEGMENT_LOCAL_AXIS = np.array([1.0, 0.0, 0.0], dtype=float)


# =========================================================
# CALIBRATION / FILTER DEFAULTS
# =========================================================

DEFAULT_GYRO_BIAS_SAMPLE_COUNT = 300
CALIBRATION_SAMPLE_COUNT = 80

DEFAULT_GYRO_DEADBAND_DEG_S = 1.0

DEFAULT_ALPHA_STABLE = 0.90
DEFAULT_ALPHA_DYNAMIC = 0.975

DEFAULT_ACC_FULL_TRUST_DEVIATION_G = 0.06
DEFAULT_ACC_NO_TRUST_DEVIATION_G = 0.30

DEFAULT_MAX_ACCEL_CORRECTION_DEG = 10.0


# =========================================================
# DATA STRUCTURES
# =========================================================

@dataclass
class Vector3:
    x: float
    y: float
    z: float


@dataclass
class Quaternion:
    w: float
    x: float
    y: float
    z: float

    def normalized(self):
        norm = math.sqrt(
            self.w * self.w
            + self.x * self.x
            + self.y * self.y
            + self.z * self.z
        )

        if norm < 1e-12:
            return Quaternion(1.0, 0.0, 0.0, 0.0)

        return Quaternion(
            self.w / norm,
            self.x / norm,
            self.y / norm,
            self.z / norm
        )

    def conjugate(self):
        return Quaternion(
            self.w,
            -self.x,
            -self.y,
            -self.z
        )

    def multiply(self, other):
        return Quaternion(
            w=(
                self.w * other.w
                - self.x * other.x
                - self.y * other.y
                - self.z * other.z
            ),
            x=(
                self.w * other.x
                + self.x * other.w
                + self.y * other.z
                - self.z * other.y
            ),
            y=(
                self.w * other.y
                - self.x * other.z
                + self.y * other.w
                + self.z * other.x
            ),
            z=(
                self.w * other.z
                + self.x * other.y
                - self.y * other.x
                + self.z * other.w
            )
        )

    def rotate_numpy_vector(self, vector: np.ndarray) -> np.ndarray:
        q_vector = Quaternion(
            0.0,
            float(vector[0]),
            float(vector[1]),
            float(vector[2])
        )

        rotated = (
            self
            .multiply(q_vector)
            .multiply(self.conjugate())
        )

        return np.array(
            [rotated.x, rotated.y, rotated.z],
            dtype=float
        )


@dataclass
class RawImuData:
    acceleration_g: Vector3
    gyroscope_deg_s: Vector3


@dataclass
class RawKneeSample:
    time_ms: float
    sample_id: int
    status: int

    thigh_imu: RawImuData
    shank_imu: RawImuData


@dataclass
class KneeState:
    time_s: float
    sample_id: int

    thigh_angle_deg: float
    shank_angle_deg: float

    relative_angle_deg: float
    knee_flexion_deg: float
    knee_phi_deg: float

    thigh_direction_vector: Vector3
    shank_direction_vector: Vector3

    thigh_q: Quaternion
    shank_q: Quaternion

    thigh_acc_norm_g: float
    shank_acc_norm_g: float

    alpha_thigh: float
    alpha_shank: float

    gyro_bias_ready: bool
    calibration_active: bool
    calibration_ready: bool


@dataclass
class FilterSettings:
    alpha_stable: float = DEFAULT_ALPHA_STABLE
    alpha_dynamic: float = DEFAULT_ALPHA_DYNAMIC

    acc_full_trust_deviation_g: float = DEFAULT_ACC_FULL_TRUST_DEVIATION_G
    acc_no_trust_deviation_g: float = DEFAULT_ACC_NO_TRUST_DEVIATION_G

    max_accel_correction_deg: float = DEFAULT_MAX_ACCEL_CORRECTION_DEG

    gyro_deadband_deg_s: float = DEFAULT_GYRO_DEADBAND_DEG_S
    gyro_bias_sample_count: int = DEFAULT_GYRO_BIAS_SAMPLE_COUNT


# =========================================================
# SERIAL PARSER
# =========================================================

class ArduinoSerialParser:
    def parse_line(self, line: str):
        line = line.strip()

        if not line:
            return None

        if line.startswith("time_ms"):
            return None

        if line.startswith("ERROR"):
            print(line)
            return None

        parts = line.split(",")

        if len(parts) != 15:
            return None

        try:
            values = [float(part) for part in parts]

            time_ms = values[0]
            sample_id = int(values[1])
            status = int(values[2])

            if not (status & STATUS_VALID_SAMPLE):
                return None

            return RawKneeSample(
                time_ms=time_ms,
                sample_id=sample_id,
                status=status,

                thigh_imu=RawImuData(
                    acceleration_g=Vector3(
                        x=values[3],
                        y=values[4],
                        z=values[5]
                    ),
                    gyroscope_deg_s=Vector3(
                        x=values[6],
                        y=values[7],
                        z=values[8]
                    )
                ),

                shank_imu=RawImuData(
                    acceleration_g=Vector3(
                        x=values[9],
                        y=values[10],
                        z=values[11]
                    ),
                    gyroscope_deg_s=Vector3(
                        x=values[12],
                        y=values[13],
                        z=values[14]
                    )
                )
            )

        except ValueError:
            return None


# =========================================================
# KNEE ESTIMATOR
# =========================================================

class KneeEstimator:
    def __init__(self, filter_settings: FilterSettings):
        self.filter_settings = filter_settings

        self.last_time_s = None

        self.thigh_angle_deg = 0.0
        self.shank_angle_deg = 0.0

        self.thigh_q = Quaternion(1.0, 0.0, 0.0, 0.0)
        self.shank_q = Quaternion(1.0, 0.0, 0.0, 0.0)

        self.thigh_direction_vector = Vector3(0.0, 0.0, -1.0)
        self.shank_direction_vector = Vector3(0.0, 0.0, -1.0)

        self.filter_initialized = False

        self.gyro_bias_ready = False
        self.gyro_bias_samples = []

        self.thigh_gyro_bias = Vector3(0.0, 0.0, 0.0)
        self.shank_gyro_bias = Vector3(0.0, 0.0, 0.0)

        self.calibration_active = False
        self.calibration_ready = False
        self.calibration_samples = []

        self.straight_leg_flexion_offset_deg = 0.0
        self.straight_leg_relative_offset_deg = 0.0

        self.last_alpha_thigh = DEFAULT_ALPHA_STABLE
        self.last_alpha_shank = DEFAULT_ALPHA_STABLE

    # -----------------------------------------------------
    # Basic vector helpers.
    # -----------------------------------------------------

    def vector3_to_numpy(self, vector: Vector3) -> np.ndarray:
        return np.array(
            [vector.x, vector.y, vector.z],
            dtype=float
        )

    def numpy_to_vector3(self, vector: np.ndarray) -> Vector3:
        return Vector3(
            x=float(vector[0]),
            y=float(vector[1]),
            z=float(vector[2])
        )

    def normalize_numpy_vector(self, vector: np.ndarray) -> np.ndarray:
        norm = np.linalg.norm(vector)

        if norm < 1e-9:
            return np.array([0.0, 0.0, -1.0], dtype=float)

        return vector / norm

    def clamp(self, value: float, low: float, high: float) -> float:
        return max(low, min(high, value))

    def acceleration_norm_g(self, acceleration_g: Vector3) -> float:
        return math.sqrt(
            acceleration_g.x * acceleration_g.x
            + acceleration_g.y * acceleration_g.y
            + acceleration_g.z * acceleration_g.z
        )

    def signed_acceleration_vector(self, acceleration_g: Vector3) -> Vector3:
        return Vector3(
            x=ACC_GRAVITY_SIGN * ACC_X_SIGN * acceleration_g.x,
            y=ACC_GRAVITY_SIGN * ACC_Y_SIGN * acceleration_g.y,
            z=ACC_GRAVITY_SIGN * ACC_Z_SIGN * acceleration_g.z
        )

    def signed_gyro_vector(self, gyroscope_deg_s: Vector3) -> Vector3:
        return Vector3(
            x=GYRO_X_SIGN * gyroscope_deg_s.x,
            y=GYRO_Y_SIGN * gyroscope_deg_s.y,
            z=GYRO_Z_SIGN * gyroscope_deg_s.z
        )

    # -----------------------------------------------------
    # Quaternion helpers.
    # -----------------------------------------------------

    def quaternion_from_axis_angle(
        self,
        axis: np.ndarray,
        angle_rad: float
    ) -> Quaternion:
        axis = self.normalize_numpy_vector(axis)

        half_angle = 0.5 * angle_rad

        return Quaternion(
            w=math.cos(half_angle),
            x=float(axis[0]) * math.sin(half_angle),
            y=float(axis[1]) * math.sin(half_angle),
            z=float(axis[2]) * math.sin(half_angle)
        ).normalized()

    def quaternion_between_vectors(
        self,
        from_vector: np.ndarray,
        to_vector: np.ndarray
    ) -> Quaternion:
        from_unit = self.normalize_numpy_vector(from_vector)
        to_unit = self.normalize_numpy_vector(to_vector)

        dot = self.clamp(
            float(np.dot(from_unit, to_unit)),
            -1.0,
            1.0
        )

        if dot > 0.999999:
            return Quaternion(1.0, 0.0, 0.0, 0.0)

        if dot < -0.999999:
            fallback_axis = np.cross(
                from_unit,
                np.array([1.0, 0.0, 0.0], dtype=float)
            )

            if np.linalg.norm(fallback_axis) < 1e-6:
                fallback_axis = np.cross(
                    from_unit,
                    np.array([0.0, 1.0, 0.0], dtype=float)
                )

            return self.quaternion_from_axis_angle(
                fallback_axis,
                math.pi
            )

        axis = np.cross(from_unit, to_unit)
        angle_rad = math.acos(dot)

        return self.quaternion_from_axis_angle(
            axis,
            angle_rad
        )

    def initialize_orientation_from_acceleration(
        self,
        acceleration_g: Vector3
    ) -> Quaternion:
        measured_gravity_body = self.normalize_numpy_vector(
            self.vector3_to_numpy(
                self.signed_acceleration_vector(acceleration_g)
            )
        )

        return self.quaternion_between_vectors(
            from_vector=measured_gravity_body,
            to_vector=WORLD_GRAVITY_VECTOR
        )

    def integrate_gyro_quaternion(
        self,
        current_q: Quaternion,
        gyroscope_deg_s: Vector3,
        dt_s: float
    ) -> Quaternion:
        gx = math.radians(gyroscope_deg_s.x)
        gy = math.radians(gyroscope_deg_s.y)
        gz = math.radians(gyroscope_deg_s.z)

        omega_q = Quaternion(
            0.0,
            gx,
            gy,
            gz
        )

        q_dot = current_q.multiply(omega_q)

        return Quaternion(
            w=current_q.w + 0.5 * q_dot.w * dt_s,
            x=current_q.x + 0.5 * q_dot.x * dt_s,
            y=current_q.y + 0.5 * q_dot.y * dt_s,
            z=current_q.z + 0.5 * q_dot.z * dt_s
        ).normalized()

    def correct_quaternion_with_acceleration(
        self,
        predicted_q: Quaternion,
        acceleration_g: Vector3,
        acceleration_norm_g: float
    ):
        alpha = self.adaptive_alpha_from_acceleration_norm(
            acceleration_norm_g
        )

        measured_gravity_body = self.normalize_numpy_vector(
            self.vector3_to_numpy(
                self.signed_acceleration_vector(acceleration_g)
            )
        )

        measured_gravity_world = predicted_q.rotate_numpy_vector(
            measured_gravity_body
        )

        measured_gravity_world = self.normalize_numpy_vector(
            measured_gravity_world
        )

        correction_q_full = self.quaternion_between_vectors(
            from_vector=measured_gravity_world,
            to_vector=WORLD_GRAVITY_VECTOR
        )

        correction_axis = np.array(
            [
                correction_q_full.x,
                correction_q_full.y,
                correction_q_full.z
            ],
            dtype=float
        )

        axis_norm = np.linalg.norm(correction_axis)

        if axis_norm < 1e-9:
            return predicted_q.normalized(), alpha

        correction_axis = correction_axis / axis_norm

        correction_angle_rad = 2.0 * math.atan2(
            axis_norm,
            correction_q_full.w
        )

        correction_angle_deg = math.degrees(correction_angle_rad)

        max_correction_deg = self.filter_settings.max_accel_correction_deg
        correction_angle_deg = self.clamp(
            correction_angle_deg,
            -max_correction_deg,
            max_correction_deg
        )

        correction_angle_rad = math.radians(correction_angle_deg)

        # The lower alpha is, the more accelerometer correction is applied.
        correction_strength = 1.0 - alpha

        partial_correction_q = self.quaternion_from_axis_angle(
            correction_axis,
            correction_strength * correction_angle_rad
        )

        corrected_q = partial_correction_q.multiply(
            predicted_q
        ).normalized()

        return corrected_q, alpha

    def update_orientation_quaternion(
        self,
        current_q: Quaternion,
        acceleration_g: Vector3,
        gyroscope_deg_s: Vector3,
        acceleration_norm_g: float,
        dt_s: float
    ):
        gyro_predicted_q = self.integrate_gyro_quaternion(
            current_q=current_q,
            gyroscope_deg_s=gyroscope_deg_s,
            dt_s=dt_s
        )

        corrected_q, alpha = self.correct_quaternion_with_acceleration(
            predicted_q=gyro_predicted_q,
            acceleration_g=acceleration_g,
            acceleration_norm_g=acceleration_norm_g
        )

        return corrected_q, alpha

    # -----------------------------------------------------
    # Compatibility helpers from previous 2D estimator.
    # -----------------------------------------------------

    def angle_from_acceleration_deg(self, acceleration_g: Vector3) -> float:
        if ROTATION_AXIS == "x":
            axis_1 = ACC_AXIS_1_SIGN * acceleration_g.y
            axis_2 = ACC_AXIS_2_SIGN * acceleration_g.z

        elif ROTATION_AXIS == "y":
            axis_1 = ACC_AXIS_1_SIGN * acceleration_g.z
            axis_2 = ACC_AXIS_2_SIGN * acceleration_g.x

        elif ROTATION_AXIS == "z":
            axis_1 = ACC_AXIS_1_SIGN * acceleration_g.y
            axis_2 = ACC_AXIS_2_SIGN * acceleration_g.x

        else:
            raise ValueError("ROTATION_AXIS must be 'x', 'y', or 'z'")

        return math.degrees(
            math.atan2(axis_1, axis_2)
        )

    def gyro_rate_for_rotation_axis_deg_s(self, gyroscope_deg_s: Vector3) -> float:
        if ROTATION_AXIS == "x":
            return GYRO_RATE_SIGN * gyroscope_deg_s.x

        if ROTATION_AXIS == "y":
            return GYRO_RATE_SIGN * gyroscope_deg_s.y

        if ROTATION_AXIS == "z":
            return GYRO_RATE_SIGN * gyroscope_deg_s.z

        raise ValueError("ROTATION_AXIS must be 'x', 'y', or 'z'")

    def apply_gyro_deadband(self, gyro_rate_deg_s: float) -> float:
        deadband = self.filter_settings.gyro_deadband_deg_s

        if abs(gyro_rate_deg_s) < deadband:
            return 0.0

        return gyro_rate_deg_s

    def apply_gyro_deadband_to_vector(self, gyro: Vector3) -> Vector3:
        return Vector3(
            x=self.apply_gyro_deadband(gyro.x),
            y=self.apply_gyro_deadband(gyro.y),
            z=self.apply_gyro_deadband(gyro.z)
        )

    def shortest_angle_error_deg(
        self,
        target_deg: float,
        reference_deg: float
    ) -> float:
        return (target_deg - reference_deg + 180.0) % 360.0 - 180.0

    def unwrap_near_reference_deg(
        self,
        new_angle_deg: float,
        reference_angle_deg: float
    ) -> float:
        error_deg = self.shortest_angle_error_deg(
            new_angle_deg,
            reference_angle_deg
        )

        return reference_angle_deg + error_deg

    def adaptive_alpha_from_acceleration_norm(
        self,
        acceleration_norm_g: float
    ) -> float:
        deviation_g = abs(acceleration_norm_g - 1.0)

        full_trust_g = self.filter_settings.acc_full_trust_deviation_g
        no_trust_g = self.filter_settings.acc_no_trust_deviation_g

        alpha_stable = self.filter_settings.alpha_stable
        alpha_dynamic = self.filter_settings.alpha_dynamic

        if no_trust_g <= full_trust_g:
            no_trust_g = full_trust_g + 0.001

        if deviation_g <= full_trust_g:
            return alpha_stable

        if deviation_g >= no_trust_g:
            return alpha_dynamic

        ratio = (
            (deviation_g - full_trust_g)
            / (no_trust_g - full_trust_g)
        )

        return (
            alpha_stable
            + ratio * (alpha_dynamic - alpha_stable)
        )

    # -----------------------------------------------------
    # Gyro bias calibration.
    # Now uses all 3 gyro axes for both IMUs.
    # -----------------------------------------------------

    def update_gyro_bias(
        self,
        thigh_gyro_deg_s: Vector3,
        shank_gyro_deg_s: Vector3
    ):
        if self.gyro_bias_ready:
            return

        self.gyro_bias_samples.append(
            (
                thigh_gyro_deg_s,
                shank_gyro_deg_s
            )
        )

        if len(self.gyro_bias_samples) >= self.filter_settings.gyro_bias_sample_count:
            thigh_x_sum = sum(sample[0].x for sample in self.gyro_bias_samples)
            thigh_y_sum = sum(sample[0].y for sample in self.gyro_bias_samples)
            thigh_z_sum = sum(sample[0].z for sample in self.gyro_bias_samples)

            shank_x_sum = sum(sample[1].x for sample in self.gyro_bias_samples)
            shank_y_sum = sum(sample[1].y for sample in self.gyro_bias_samples)
            shank_z_sum = sum(sample[1].z for sample in self.gyro_bias_samples)

            n = len(self.gyro_bias_samples)

            self.thigh_gyro_bias = Vector3(
                x=thigh_x_sum / n,
                y=thigh_y_sum / n,
                z=thigh_z_sum / n
            )

            self.shank_gyro_bias = Vector3(
                x=shank_x_sum / n,
                y=shank_y_sum / n,
                z=shank_z_sum / n
            )

            self.gyro_bias_samples = []
            self.gyro_bias_ready = True

    def restart_gyro_bias_calibration(self):
        self.gyro_bias_ready = False
        self.gyro_bias_samples = []

        self.thigh_gyro_bias = Vector3(0.0, 0.0, 0.0)
        self.shank_gyro_bias = Vector3(0.0, 0.0, 0.0)

    def subtract_gyro_bias(
        self,
        gyro: Vector3,
        bias: Vector3
    ) -> Vector3:
        return Vector3(
            x=gyro.x - bias.x,
            y=gyro.y - bias.y,
            z=gyro.z - bias.z
        )

    # -----------------------------------------------------
    # 3D segment and knee calculations.
    # -----------------------------------------------------

    def direction_angle_in_sagittal_plane_deg(
        self,
        direction_vector: Vector3
    ) -> float:
        direction = self.vector3_to_numpy(direction_vector)
        direction = self.normalize_numpy_vector(direction)

        return math.degrees(
            math.atan2(
                direction[0],
                -direction[2]
            )
        )

    def knee_flexion_from_3d_vectors_deg(
        self,
        thigh_direction_vector: Vector3,
        shank_direction_vector: Vector3
    ) -> float:
        thigh = self.normalize_numpy_vector(
            self.vector3_to_numpy(thigh_direction_vector)
        )

        shank = self.normalize_numpy_vector(
            self.vector3_to_numpy(shank_direction_vector)
        )

        dot = self.clamp(
            float(np.dot(thigh, shank)),
            -1.0,
            1.0
        )

        return math.degrees(
            math.acos(dot)
        )

    def start_straight_leg_calibration(self):
        self.calibration_active = True
        self.calibration_ready = False
        self.calibration_samples = []

    def update_straight_leg_calibration(
        self,
        relative_angle_deg: float,
        knee_flexion_3d_deg: float
    ):
        if not self.calibration_active:
            return

        self.calibration_samples.append(
            (
                relative_angle_deg,
                knee_flexion_3d_deg
            )
        )

        if len(self.calibration_samples) >= CALIBRATION_SAMPLE_COUNT:
            self.straight_leg_relative_offset_deg = (
                sum(sample[0] for sample in self.calibration_samples)
                / len(self.calibration_samples)
            )

            self.straight_leg_flexion_offset_deg = (
                sum(sample[1] for sample in self.calibration_samples)
                / len(self.calibration_samples)
            )

            self.calibration_samples = []
            self.calibration_active = False
            self.calibration_ready = True

    # -----------------------------------------------------
    # Main processing.
    # -----------------------------------------------------

    def process_sample(self, raw_sample: RawKneeSample) -> KneeState:
        current_time_s = raw_sample.time_ms / 1000.0

        if self.last_time_s is None:
            dt_s = 0.01
        else:
            dt_s = current_time_s - self.last_time_s

            if dt_s <= 0.0 or dt_s > 0.2:
                dt_s = 0.01

        self.last_time_s = current_time_s

        thigh_acc_norm_g = self.acceleration_norm_g(
            raw_sample.thigh_imu.acceleration_g
        )

        shank_acc_norm_g = self.acceleration_norm_g(
            raw_sample.shank_imu.acceleration_g
        )

        thigh_gyro_signed = self.signed_gyro_vector(
            raw_sample.thigh_imu.gyroscope_deg_s
        )

        shank_gyro_signed = self.signed_gyro_vector(
            raw_sample.shank_imu.gyroscope_deg_s
        )

        self.update_gyro_bias(
            thigh_gyro_signed,
            shank_gyro_signed
        )

        thigh_gyro_corrected = self.subtract_gyro_bias(
            thigh_gyro_signed,
            self.thigh_gyro_bias
        )

        shank_gyro_corrected = self.subtract_gyro_bias(
            shank_gyro_signed,
            self.shank_gyro_bias
        )

        thigh_gyro_corrected = self.apply_gyro_deadband_to_vector(
            thigh_gyro_corrected
        )

        shank_gyro_corrected = self.apply_gyro_deadband_to_vector(
            shank_gyro_corrected
        )

        if not self.filter_initialized:
            self.thigh_q = self.initialize_orientation_from_acceleration(
                raw_sample.thigh_imu.acceleration_g
            )

            self.shank_q = self.initialize_orientation_from_acceleration(
                raw_sample.shank_imu.acceleration_g
            )

            self.filter_initialized = True

        else:
            self.thigh_q, self.last_alpha_thigh = self.update_orientation_quaternion(
                current_q=self.thigh_q,
                acceleration_g=raw_sample.thigh_imu.acceleration_g,
                gyroscope_deg_s=thigh_gyro_corrected,
                acceleration_norm_g=thigh_acc_norm_g,
                dt_s=dt_s
            )

            self.shank_q, self.last_alpha_shank = self.update_orientation_quaternion(
                current_q=self.shank_q,
                acceleration_g=raw_sample.shank_imu.acceleration_g,
                gyroscope_deg_s=shank_gyro_corrected,
                acceleration_norm_g=shank_acc_norm_g,
                dt_s=dt_s
            )

        thigh_direction_np = self.thigh_q.rotate_numpy_vector(
            SEGMENT_LOCAL_AXIS
        )

        shank_direction_np = self.shank_q.rotate_numpy_vector(
            SEGMENT_LOCAL_AXIS
        )

        thigh_direction_np = self.normalize_numpy_vector(
            thigh_direction_np
        )

        shank_direction_np = self.normalize_numpy_vector(
            shank_direction_np
        )

        thigh_direction_vector = self.numpy_to_vector3(
            thigh_direction_np
        )

        shank_direction_vector = self.numpy_to_vector3(
            shank_direction_np
        )

        self.thigh_direction_vector = thigh_direction_vector
        self.shank_direction_vector = shank_direction_vector

        self.thigh_angle_deg = self.direction_angle_in_sagittal_plane_deg(
            thigh_direction_vector
        )

        self.shank_angle_deg = self.direction_angle_in_sagittal_plane_deg(
            shank_direction_vector
        )

        raw_relative_angle_deg = self.shortest_angle_error_deg(
            self.shank_angle_deg,
            self.thigh_angle_deg
        )

        relative_angle_deg = (
            RELATIVE_ANGLE_SIGN * raw_relative_angle_deg
        )

        raw_knee_flexion_3d_deg = self.knee_flexion_from_3d_vectors_deg(
            thigh_direction_vector,
            shank_direction_vector
        )

        self.update_straight_leg_calibration(
            relative_angle_deg=relative_angle_deg,
            knee_flexion_3d_deg=raw_knee_flexion_3d_deg
        )

        knee_flexion_deg = abs(
            raw_knee_flexion_3d_deg
            - self.straight_leg_flexion_offset_deg
        )

        knee_phi_deg = 180.0 - knee_flexion_deg

        return KneeState(
            time_s=current_time_s,
            sample_id=raw_sample.sample_id,

            thigh_angle_deg=self.thigh_angle_deg,
            shank_angle_deg=self.shank_angle_deg,

            relative_angle_deg=relative_angle_deg,
            knee_flexion_deg=knee_flexion_deg,
            knee_phi_deg=knee_phi_deg,

            thigh_direction_vector=thigh_direction_vector,
            shank_direction_vector=shank_direction_vector,

            thigh_q=self.thigh_q,
            shank_q=self.shank_q,

            thigh_acc_norm_g=thigh_acc_norm_g,
            shank_acc_norm_g=shank_acc_norm_g,

            alpha_thigh=self.last_alpha_thigh,
            alpha_shank=self.last_alpha_shank,

            gyro_bias_ready=self.gyro_bias_ready,
            calibration_active=self.calibration_active,
            calibration_ready=self.calibration_ready
        )


# =========================================================
# VISUAL MODEL
# =========================================================

class KneeVisualModel:
    def vector3_to_numpy(self, vector: Vector3) -> np.ndarray:
        return np.array(
            [vector.x, vector.y, vector.z],
            dtype=float
        )

    def normalized_or_default(self, vector: np.ndarray) -> np.ndarray:
        norm = np.linalg.norm(vector)

        if norm < 1e-9:
            return np.array([0.0, 0.0, -1.0], dtype=float)

        return vector / norm

    def calculate_points(self, knee_state: KneeState):
        hip = np.array([0.0, 0.0, 0.0], dtype=float)

        thigh_direction = self.normalized_or_default(
            self.vector3_to_numpy(knee_state.thigh_direction_vector)
        )

        shank_direction = self.normalized_or_default(
            self.vector3_to_numpy(knee_state.shank_direction_vector)
        )

        knee = hip + THIGH_LENGTH_M * thigh_direction
        ankle = knee + SHANK_LENGTH_M * shank_direction

        return hip, knee, ankle


# =========================================================
# GUI
# =========================================================

class Knee3DViewer(QtWidgets.QWidget):
    def __init__(self):
        super().__init__()

        self.filter_settings = FilterSettings()

        self.serial_connection = serial.Serial(
            SERIAL_PORT,
            BAUD_RATE,
            timeout=0.05
        )

        self.serial_connection.reset_input_buffer()

        self.parser = ArduinoSerialParser()
        self.estimator = KneeEstimator(
            filter_settings=self.filter_settings
        )
        self.visual_model = KneeVisualModel()

        self.setWindowTitle("Knee IMU Viewer")
        self.resize(1500, 950)

        self.build_gui()

        self.timer = QtCore.QTimer()
        self.timer.timeout.connect(self.update_from_serial)
        self.timer.start(GUI_UPDATE_INTERVAL_MS)

    # -----------------------------------------------------
    # Slider helper with edge explanations.
    # -----------------------------------------------------

    def create_slider_row(
        self,
        label_text: str,
        left_effect_text: str,
        right_effect_text: str,
        min_value: int,
        max_value: int,
        initial_value: int,
        on_change
    ):
        row = QtWidgets.QHBoxLayout()

        label = QtWidgets.QLabel(label_text)
        label.setFixedWidth(210)

        left_effect_label = QtWidgets.QLabel(left_effect_text)
        left_effect_label.setFixedWidth(240)
        left_effect_label.setStyleSheet("color: gray;")

        slider = QtWidgets.QSlider(QtCore.Qt.Horizontal)
        slider.setMinimum(min_value)
        slider.setMaximum(max_value)
        slider.setValue(initial_value)

        right_effect_label = QtWidgets.QLabel(right_effect_text)
        right_effect_label.setFixedWidth(250)
        right_effect_label.setStyleSheet("color: gray;")

        value_label = QtWidgets.QLabel("")
        value_label.setFixedWidth(100)

        def handle_change(value):
            on_change(value)
            value_label.setText(self.slider_value_text(label_text))

        slider.valueChanged.connect(handle_change)

        row.addWidget(label)
        row.addWidget(left_effect_label)
        row.addWidget(slider)
        row.addWidget(right_effect_label)
        row.addWidget(value_label)

        handle_change(initial_value)

        return row

    def slider_value_text(self, label_text: str) -> str:
        if "Stable alpha" in label_text:
            return f"{self.filter_settings.alpha_stable:.3f}"

        if "Dynamic alpha" in label_text:
            return f"{self.filter_settings.alpha_dynamic:.3f}"

        if "Full trust" in label_text:
            return f"{self.filter_settings.acc_full_trust_deviation_g:.3f}g"

        if "No trust" in label_text:
            return f"{self.filter_settings.acc_no_trust_deviation_g:.3f}g"

        if "Max accel correction" in label_text:
            return f"{self.filter_settings.max_accel_correction_deg:.1f}°"

        if "Gyro deadband" in label_text:
            return f"{self.filter_settings.gyro_deadband_deg_s:.2f}°/s"

        if "Gyro bias samples" in label_text:
            return f"{self.filter_settings.gyro_bias_sample_count:d}"

        return ""

    # -----------------------------------------------------
    # GUI construction.
    # -----------------------------------------------------

    def build_gui(self):
        main_layout = QtWidgets.QVBoxLayout(self)
        main_layout.setContentsMargins(4, 4, 4, 4)
        main_layout.setSpacing(4)

        control_panel = QtWidgets.QWidget()
        control_layout = QtWidgets.QVBoxLayout(control_panel)
        control_layout.setContentsMargins(0, 0, 0, 0)
        control_layout.setSpacing(2)

        button_row = QtWidgets.QHBoxLayout()

        self.calibrate_button = QtWidgets.QPushButton(
            "Calibrate Straight Leg = 180°"
        )
        self.calibrate_button.setFixedHeight(30)
        self.calibrate_button.clicked.connect(self.start_calibration)

        self.gyro_bias_button = QtWidgets.QPushButton(
            "Recalibrate Gyro Bias"
        )
        self.gyro_bias_button.setFixedHeight(30)
        self.gyro_bias_button.clicked.connect(self.restart_gyro_bias_calibration)

        button_row.addWidget(self.calibrate_button)
        button_row.addWidget(self.gyro_bias_button)
        button_row.addStretch()

        control_layout.addLayout(button_row)

        control_layout.addLayout(
            self.create_slider_row(
                label_text="Stable alpha",
                left_effect_text="Left: less drift, more jitter",
                right_effect_text="Right: smoother, more drift",
                min_value=500,
                max_value=990,
                initial_value=int(DEFAULT_ALPHA_STABLE * 1000),
                on_change=self.set_alpha_stable_from_slider
            )
        )

        control_layout.addLayout(
            self.create_slider_row(
                label_text="Dynamic alpha",
                left_effect_text="Left: accel corrects during motion",
                right_effect_text="Right: gyro dominates motion",
                min_value=800,
                max_value=999,
                initial_value=int(DEFAULT_ALPHA_DYNAMIC * 1000),
                on_change=self.set_alpha_dynamic_from_slider
            )
        )

        control_layout.addLayout(
            self.create_slider_row(
                label_text="Full trust deviation",
                left_effect_text="Left: accel trusted only near 1g",
                right_effect_text="Right: accel trusted more easily",
                min_value=0,
                max_value=500,
                initial_value=int(DEFAULT_ACC_FULL_TRUST_DEVIATION_G * 1000),
                on_change=self.set_full_trust_deviation_from_slider
            )
        )

        control_layout.addLayout(
            self.create_slider_row(
                label_text="No trust deviation",
                left_effect_text="Left: rejects accel quickly",
                right_effect_text="Right: tolerates disturbed accel",
                min_value=20,
                max_value=1200,
                initial_value=int(DEFAULT_ACC_NO_TRUST_DEVIATION_G * 1000),
                on_change=self.set_no_trust_deviation_from_slider
            )
        )

        control_layout.addLayout(
            self.create_slider_row(
                label_text="Max accel correction",
                left_effect_text="Left: slow correction, less snapping",
                right_effect_text="Right: faster correction, more snapping",
                min_value=1,
                max_value=500,
                initial_value=int(DEFAULT_MAX_ACCEL_CORRECTION_DEG * 10),
                on_change=self.set_max_accel_correction_from_slider
            )
        )

        control_layout.addLayout(
            self.create_slider_row(
                label_text="Gyro deadband",
                left_effect_text="Left: detects tiny movement",
                right_effect_text="Right: kills drift, ignores slow motion",
                min_value=0,
                max_value=100,
                initial_value=int(DEFAULT_GYRO_DEADBAND_DEG_S * 10),
                on_change=self.set_gyro_deadband_from_slider
            )
        )

        control_layout.addLayout(
            self.create_slider_row(
                label_text="Gyro bias samples",
                left_effect_text="Left: fast startup, noisier bias",
                right_effect_text="Right: slower startup, cleaner bias",
                min_value=50,
                max_value=1000,
                initial_value=DEFAULT_GYRO_BIAS_SAMPLE_COUNT,
                on_change=self.set_gyro_bias_samples_from_slider
            )
        )

        main_layout.addWidget(control_panel)

        self.view = gl.GLViewWidget()
        self.view.setCameraPosition(
            distance=1.7,
            elevation=18,
            azimuth=-70
        )

        main_layout.addWidget(self.view, stretch=1)

        grid = gl.GLGridItem()
        grid.setSize(2.0, 2.0)
        grid.setSpacing(0.1, 0.1)
        self.view.addItem(grid)

        axis_length = 0.65
        axis_width = 4

        self.world_x_axis = gl.GLLinePlotItem(
            pos=np.array([
                [0.0, 0.0, 0.0],
                [axis_length, 0.0, 0.0]
            ], dtype=float),
            color=(1.0, 0.0, 0.0, 0.5),
            width=axis_width,
            antialias=True
        )

        self.world_y_axis = gl.GLLinePlotItem(
            pos=np.array([
                [0.0, 0.0, 0.0],
                [0.0, axis_length, 0.0]
            ], dtype=float),
            color=(0.0, 1.0, 0.0, 0.5),
            width=axis_width,
            antialias=True
        )

        self.world_z_axis = gl.GLLinePlotItem(
            pos=np.array([
                [0.0, 0.0, 0.0],
                [0.0, 0.0, axis_length]
            ], dtype=float),
            color=(0.45, 0.2, 1.0, 0.5),
            width=axis_width,
            antialias=True
        )

        self.view.addItem(self.world_x_axis)
        self.view.addItem(self.world_y_axis)
        self.view.addItem(self.world_z_axis)

        self.thigh_line = gl.GLLinePlotItem(
            width=8,
            color=(0.1, 0.6, 1.0, 1.0)
        )

        self.shank_line = gl.GLLinePlotItem(
            width=8,
            color=(1.0, 0.35, 0.1, 1.0)
        )

        self.hip_dot = gl.GLScatterPlotItem(
            size=14,
            color=(1.0, 1.0, 1.0, 1.0)
        )

        self.knee_dot = gl.GLScatterPlotItem(
            size=14,
            color=(1.0, 1.0, 1.0, 1.0)
        )

        self.ankle_dot = gl.GLScatterPlotItem(
            size=14,
            color=(1.0, 1.0, 1.0, 1.0)
        )

        self.view.addItem(self.thigh_line)
        self.view.addItem(self.shank_line)

        self.view.addItem(self.hip_dot)
        self.view.addItem(self.knee_dot)
        self.view.addItem(self.ankle_dot)

    # -----------------------------------------------------
    # Slider callbacks.
    # -----------------------------------------------------

    def set_alpha_stable_from_slider(self, value: int):
        self.filter_settings.alpha_stable = value / 1000.0

    def set_alpha_dynamic_from_slider(self, value: int):
        self.filter_settings.alpha_dynamic = value / 1000.0

    def set_full_trust_deviation_from_slider(self, value: int):
        self.filter_settings.acc_full_trust_deviation_g = value / 1000.0

    def set_no_trust_deviation_from_slider(self, value: int):
        self.filter_settings.acc_no_trust_deviation_g = value / 1000.0

    def set_max_accel_correction_from_slider(self, value: int):
        self.filter_settings.max_accel_correction_deg = value / 10.0

    def set_gyro_deadband_from_slider(self, value: int):
        self.filter_settings.gyro_deadband_deg_s = value / 10.0

    def set_gyro_bias_samples_from_slider(self, value: int):
        self.filter_settings.gyro_bias_sample_count = int(value)

    # -----------------------------------------------------
    # Calibration buttons.
    # -----------------------------------------------------

    def start_calibration(self):
        self.estimator.start_straight_leg_calibration()

        try:
            self.serial_connection.write(b"C\n")
        except serial.SerialException:
            pass

    def restart_gyro_bias_calibration(self):
        self.estimator.restart_gyro_bias_calibration()

    # -----------------------------------------------------
    # Serial update loop.
    # -----------------------------------------------------

    def update_from_serial(self):
        latest_state = None

        try:
            while self.serial_connection.in_waiting:
                raw_bytes = self.serial_connection.readline()
                line = raw_bytes.decode("ascii", errors="ignore").strip()

                raw_sample = self.parser.parse_line(line)

                if raw_sample is None:
                    continue

                latest_state = self.estimator.process_sample(raw_sample)

        except serial.SerialException:
            self.setWindowTitle("Knee IMU Viewer | Serial error")
            return

        if latest_state is not None:
            self.draw_state(latest_state)

    # -----------------------------------------------------
    # Draw estimator output directly.
    # -----------------------------------------------------

    def draw_state(self, knee_state: KneeState):
        hip, knee, ankle = self.visual_model.calculate_points(
            knee_state
        )

        self.thigh_line.setData(
            pos=np.array([hip, knee], dtype=float)
        )

        self.shank_line.setData(
            pos=np.array([knee, ankle], dtype=float)
        )

        self.hip_dot.setData(
            pos=np.array([hip], dtype=float)
        )

        self.knee_dot.setData(
            pos=np.array([knee], dtype=float)
        )

        self.ankle_dot.setData(
            pos=np.array([ankle], dtype=float)
        )

        if not knee_state.gyro_bias_ready:
            status_text = "GYRO BIAS CALIBRATING"
        elif knee_state.calibration_active:
            status_text = "STRAIGHT LEG CALIBRATING"
        elif knee_state.calibration_ready:
            status_text = "CALIBRATED"
        else:
            status_text = "NOT CALIBRATED"

        self.setWindowTitle(
            f"Knee IMU Viewer | "
            f"3D orientation vectors | "
            f"sample: {knee_state.sample_id} | "
            f"thigh sagittal: {knee_state.thigh_angle_deg:.1f}° | "
            f"shank sagittal: {knee_state.shank_angle_deg:.1f}° | "
            f"relative sagittal: {knee_state.relative_angle_deg:.1f}° | "
            f"flexion 3D: {knee_state.knee_flexion_deg:.1f}° | "
            f"knee φ: {knee_state.knee_phi_deg:.1f}° | "
            f"Tvec: "
            f"({knee_state.thigh_direction_vector.x:.2f}, "
            f"{knee_state.thigh_direction_vector.y:.2f}, "
            f"{knee_state.thigh_direction_vector.z:.2f}) | "
            f"Svec: "
            f"({knee_state.shank_direction_vector.x:.2f}, "
            f"{knee_state.shank_direction_vector.y:.2f}, "
            f"{knee_state.shank_direction_vector.z:.2f}) | "
            f"|aT|: {knee_state.thigh_acc_norm_g:.2f}g | "
            f"|aS|: {knee_state.shank_acc_norm_g:.2f}g | "
            f"αT: {knee_state.alpha_thigh:.3f} | "
            f"αS: {knee_state.alpha_shank:.3f} | "
            f"deadband: {self.filter_settings.gyro_deadband_deg_s:.2f}°/s | "
            f"bias samples: {self.filter_settings.gyro_bias_sample_count:d} | "
            f"{status_text}"
        )

    def closeEvent(self, event):
        if self.serial_connection.is_open:
            self.serial_connection.close()

        event.accept()


# =========================================================
# MAIN
# =========================================================

if __name__ == "__main__":
    app = QtWidgets.QApplication(sys.argv)

    window = Knee3DViewer()
    window.show()

    sys.exit(app.exec_())