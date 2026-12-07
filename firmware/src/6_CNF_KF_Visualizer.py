#!/usr/bin/env python3
"""Live monitor and CSV logger for the PI + CNF dual-motor controller.

Pairs with 6_CNF_KF_main.cpp (5_CNF_main.cpp plus an elbow Kalman filter).
This program shows:
    - A 3D arm view
    - Target and measured joint angles
    - Target and measured angular velocity, plus the Kalman velocity
    - Signed PWM commands
    - Motor 2 CNF terms: linear part, nonlinear part, saturated output, rho

Press l to start or stop CSV logging. Each log row is one STATE sample
(20 Hz) merged with the matching VELOCITY, CONTROL2, CNF, KF and SAFETY
values. kf_vel_deg_s (Kalman) and ema_vel_deg_s (old method) are both logged
in every run, whichever one the controller is using.
Logs are saved in a cnf_logs folder next to this script.

Keyboard controls:
    j       Select Motor 1
    k       Select Motor 2
    0-9     Send a preset target angle
    x       Start or stop oscillation
    left/a  Move the selected motor in reverse/down
    right/d Move the selected motor forward/up
    s/e/p   Stop both motors
    space   Stop both motors
    r       Zero both IMUs and encoders
    m       Print the controller menu
    n       Switch the selected motor between PI and CNF
    f       Motor 2 uses the Kalman filter angle/velocity on/off
    l       Start or stop CSV logging
    c       Clear values shown by Python
    g       Clear graph history
    q       Close the monitor
"""

# Name guide:
# ang = angle, vel = velocity, tgt = target, pwm = motor command
# prev = previous, hist = history, ser = serial, disp = display
# All custom variable names are 10 characters or less.

from __future__ import annotations

import csv
import re
import threading
import time
from collections import deque
from datetime import datetime
from pathlib import Path

import matplotlib.animation as animation
import matplotlib.pyplot as plt
import numpy as np
import serial

# Matplotlib has its own shortcuts (l = log scale, g = grid, k = x log scale,
# s = save, q = quit, p = pan, r = home, c = back). Turn them off so the
# monitor's keys only reach the controller.
for _key in list(plt.rcParams):
    if _key.startswith("keymap."):
        plt.rcParams[_key] = []


# =====================================================
# Configuration
# =====================================================

# Change this when the controller appears on a different COM port.
port1 = "/dev/cu.usbmodem202183301"
SER_PORT = port1
BAUD_RATE = 230400
SER_TOUT = 0.1

# Reduced layout: the 3D arm is slightly smaller and the graphs get more width.
WIN_SIZE = (15, 12.5)
ARM_W = 0.72
GRAPH_W = 1.28

HIST_N = 1200
ANIM_MS = 35

# Approximate segment lengths used only by the 3D picture.
SH_TO_IMU = 1.0
IMU_TO_ELB = 5.25
ELB_TO_IMU = 3.0
IMU_TO_HND = 1.0

IMU_AXIS = np.array([1.0, 0.0, 0.0])
UP_DIR = -1.0
FR_DIR = -1.0

RAW_PRINT = False

# CSV logs are written next to this script.
LOG_DIR = Path(__file__).resolve().parent / "cnf_logs"

# Controller-unit range of the CNF plot (uFull = 20 in the firmware).
U_FULL = 20.0

# Motor 2 keeps a separate color so it is easy to distinguish.
M1_COLOR = "tab:blue"
M2_COLOR = "tab:orange"

# Used only when an older controller does not send VELOCITY data.
MEAS_A = 0.25
TGT_A = 0.50
MIN_DT = 0.001
MAX_DT = 0.250
VEL_TOL = 0.005


# =====================================================
# Quaternion math used by the 3D arm picture
# =====================================================

def multiply_quaternions(q1: np.ndarray, q2: np.ndarray) -> np.ndarray:
    w1, x1, y1, z1 = q1
    w2, x2, y2, z2 = q2

    return np.array(
        [
            w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
            w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
            w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        ],
        dtype=float,
    )


def normalize_quaternion(q: np.ndarray) -> np.ndarray:
    q = np.asarray(q, dtype=float)
    magnitude = np.linalg.norm(q)

    if magnitude < 1e-12:
        return np.array([1.0, 0.0, 0.0, 0.0])

    return q / magnitude


def conjugate_quaternion(q: np.ndarray) -> np.ndarray:
    q = normalize_quaternion(q)
    return np.array([q[0], -q[1], -q[2], -q[3]])


def rotate_vector_by_quaternion(
    vector: np.ndarray,
    quaternion: np.ndarray,
) -> np.ndarray:
    quaternion = normalize_quaternion(quaternion)
    vecQuat = np.array(
        [0.0, vector[0], vector[1], vector[2]],
        dtype=float,
    )

    rotated = multiply_quaternions(
        multiply_quaternions(quaternion, vecQuat),
        conjugate_quaternion(quaternion),
    )

    return rotated[1:]


def normalize_vector(vector: np.ndarray) -> np.ndarray:
    vector = np.asarray(vector, dtype=float)
    magnitude = np.linalg.norm(vector)

    if magnitude < 1e-12:
        return np.array([0.0, 0.0, -1.0])

    return vector / magnitude


# Rotates the IMU coordinate system into the display coordinate system.
DISP_BASE = np.array(
    [-0.7071067811865476, 0.0, 0.7071067811865476, 0.0]
)
DISP_ADD = np.array(
    [-0.7071067811865476, 0.0, 0.0, 0.7071067811865476]
)
DISP_ROT = multiply_quaternions(
    DISP_ADD,
    DISP_BASE,
)


# =====================================================
# Serial data and live values
# =====================================================

FLOAT_RE = r"[-+]?\d*\.?\d+(?:[eE][-+]?\d+)?"

QUAT_RE = re.compile(
    rf"^\s*(qUpperZeroed|qForearmZeroed|qJointZeroed)\s*:\s*"
    rf"({FLOAT_RE}),\s*({FLOAT_RE}),\s*"
    rf"({FLOAT_RE}),\s*({FLOAT_RE})\s*$"
)

serMsgs: deque[str] = deque()
stopProg = threading.Event()
ctrlSer: serial.Serial | None = None


def make_default_system_data() -> dict[str, object]:
    return {
        "upper_quaternion": np.array([1.0, 0.0, 0.0, 0.0]),
        "forearm_quaternion": np.array([1.0, 0.0, 0.0, 0.0]),
        "joint_quaternion": np.array([1.0, 0.0, 0.0, 0.0]),
        "board_time_s": 0.0,
        "selMotor": "M2",
        "m1_mode": "Idle",
        "m1_target": 0.0,
        "m1_current": 0.0,
        "m1_error": 0.0,
        "m1_pwm": 0,
        "m1_u_cmd": 0.0,
        "m1_counts": 0,
        "m1Vel": 0.0,
        "m1TgtVel": 0.0,
        "m2_mode": "Idle",
        "m2_target": 0.0,
        "m2_current": 0.0,
        "m2_error": 0.0,
        "m2_pwm": 0,
        "m2_u_cmd": 0.0,
        "m2_counts": 0,
        "m2Vel": 0.0,
        "m2TgtVel": 0.0,
        "m2_p_term": 0.0,
        "m2_i_term": 0.0,
        "m2_velocity_term": 0.0,
        "m2_raw_velocity_term": 0.0,
        "m2_velocity_limit_active": False,
        "m2_direction_protection_active": False,
        "m2_saved_drive_direction": 0,
        "m2_integral_state": 0.0,
        "m2_unsaturated_output": 0.0,
        "m2_saturated_output": 0.0,
        "m2_saturation_state": 0,
        "m2_active_pwm_limit": 0,
        "m2_slow_zone_active": False,
        "m2_brake_active": False,
        "m2_settled": False,
        "m2_actual_dt_s": 0.0,
        "m2_integration_dt_s": 0.0,
        "m2_long_control_gap": False,
        "control2_source": "Waiting for controller data",
        "velocity_source": "Waiting for controller data",
        "upAng": 0.0,
        "elbAng": 0.0,
        "spikeCnt": 0,
        "state_ok": 0,  # different
        "state_bad": 0, # different
        "state_seq": 0, # different
        "lines_read": 0,
        "quaternion_lines_read": 0,
        # CNF line
        "m1_ctrl": "?",
        "m2_ctrl": "?",
        "cnf_e": 0.0,
        "cnf_edot": 0.0,
        "cnf_rho": 0.0,
        "cnf_ulin": 0.0,
        "cnf_unl": 0.0,
        "cnf_uff": 0.0,
        "cnf_uraw": 0.0,
        "cnf_usat": 0.0,
        "cnf_desacc": 0.0,
        # SAFETY line
        "low_limit": 0,
        "up_limit": 0,
        "m2_enc": 0,
        "raw_joint": 0.0,
        "filt_joint": 0.0,
        "zero_off": 0.0,
        "zero_cnt": 0,
        # KF line
        "kf_on": 0,
        "kf_z": 0.0,
        "kf_ang": 0.0,
        "kf_vel": 0.0,
        "kf_ema": 0.0,
        "kf_innov": 0.0,
        "kf_gated": 0,
        "kf_rej": 0,
        "kf_p11": 0.0,
        "kf_p22": 0.0,
    }


sysData = make_default_system_data()

# Previous values are kept only for the older-controller backup calculation.
_prevTime: float | None = None
_prevM1A: float = 0.0
_prevM1T: float = 0.0
_prevM2A: float = 0.0
_prevM2T: float = 0.0
_lastVelT: float | None = None

def clear_live_values() -> None:
    """Clear the values shown by Python without moving the motors."""
    sysData.clear()
    sysData.update(make_default_system_data())


def open_serial_port(port: str, baud_rate: int) -> serial.Serial | None:
    try:
        connection = serial.Serial(
            port,
            baud_rate,
            timeout=SER_TOUT,
        )
        print(f"Opened serial port {port} at {baud_rate} baud.")
        return connection

    except (serial.SerialException, OSError) as error:
        print(f"Could not open serial port {port}: {error}")
        return None


def send_serial_command(text: str) -> None:
    if ctrlSer is None or not ctrlSer.is_open:
        print("Serial port is not open.")
        return

    try:
        ctrlSer.write(text.encode("utf-8"))
        ctrlSer.flush()
        print(f"Sent: {text!r}")

    except (serial.SerialException, OSError) as error:
        print(f"Could not send command: {error}")


def read_serial_lines(connection: serial.Serial) -> None:
    try:
        while not stopProg.is_set():
            try:
                raw_line = connection.readline()
            except (serial.SerialException, OSError):
                break

            if not raw_line:
                continue

            line = raw_line.decode(errors="ignore").strip()

            if line:
                if RAW_PRINT:
                    print("RAW:", line)

                serMsgs.append(line)

    finally:
        try:
            connection.close()
        except (serial.SerialException, OSError):
            pass


def apply_low_pass_filter(previous: float, new_value: float, alpha: float) -> float:
    """Smooth a backup velocity value."""
    return alpha * new_value + (1.0 - alpha) * previous


def parse_velocity_line(line: str) -> bool:
    """Read exact velocity values used inside the controller.

    Expected format:
        VELOCITY,time_ms,
        m1_desired_velocity,m1_measured_velocity,
        m2_desired_velocity,m2_measured_velocity
    """
    global _lastVelT

    parts = [part.strip() for part in line.split(",")]

    if len(parts) != 6 or parts[0] != "VELOCITY":
        return False

    try:
        time_s = float(parts[1]) / 1000.0
        sysData["m1TgtVel"] = float(parts[2])
        sysData["m1Vel"] = float(parts[3])
        sysData["m2TgtVel"] = float(parts[4])
        sysData["m2Vel"] = float(parts[5])
    except ValueError:
        return False

    sysData["velocity_source"] = "Controller internal values"
    _lastVelT = time_s
    return True


def parse_control2_line(line: str) -> bool:
    """Read extra Motor 2 control values."""
    parts = [part.strip() for part in line.split(",")]

    # The current controller sends 20 fields. The older controller sent 16.
    # Accept both formats so this monitor can work with either version.
    if len(parts) not in {16, 20} or parts[0] != "CONTROL2":
        return False

    try:
        float(parts[1])  # Check that the timestamp is a number.
        sysData["m2_p_term"] = float(parts[2])
        sysData["m2_i_term"] = float(parts[3])
        sysData["m2_velocity_term"] = float(parts[4])
        sysData["m2_integral_state"] = float(parts[5])
        sysData["m2_unsaturated_output"] = float(parts[6])
        sysData["m2_saturated_output"] = float(parts[7])
        sysData["m2_saturation_state"] = int(parts[8])
        sysData["m2_active_pwm_limit"] = int(parts[9])
        sysData["m2_slow_zone_active"] = bool(int(parts[10]))
        sysData["m2_brake_active"] = bool(int(parts[11]))
        sysData["m2_settled"] = bool(int(parts[12]))
        sysData["m2_actual_dt_s"] = float(parts[13])
        sysData["m2_integration_dt_s"] = float(parts[14])
        sysData["m2_long_control_gap"] = bool(int(parts[15]))

        if len(parts) == 20:
            sysData["m2_raw_velocity_term"] = float(parts[16])
            sysData["m2_velocity_limit_active"] = bool(int(parts[17]))
            sysData["m2_direction_protection_active"] = bool(
                int(parts[18])
            )
            sysData["m2_saved_drive_direction"] = int(parts[19])
        else:
            sysData["m2_raw_velocity_term"] = sysData[
                "m2_velocity_term"
            ]
            sysData["m2_velocity_limit_active"] = False
            sysData["m2_direction_protection_active"] = False
            sysData["m2_saved_drive_direction"] = 0
    except ValueError:
        return False

    sysData["control2_source"] = "Controller internal values"
    return True

def parse_cnf_line(line: str) -> bool:
    """Read the Motor 2 CNF diagnostics.

    CNF,time_ms,m1_ctrl,m2_ctrl,e_deg,edot_deg_s,rho,
    u_lin,u_nl,u_ff,u_raw,u_sat,des_acc
    """
    parts = [part.strip() for part in line.split(",")]

    if len(parts) != 13 or parts[0] != "CNF":
        return False

    try:
        float(parts[1])
        sysData["m1_ctrl"] = parts[2]
        sysData["m2_ctrl"] = parts[3]
        sysData["cnf_e"] = float(parts[4])
        sysData["cnf_edot"] = float(parts[5])
        sysData["cnf_rho"] = float(parts[6])
        sysData["cnf_ulin"] = float(parts[7])
        sysData["cnf_unl"] = float(parts[8])
        sysData["cnf_uff"] = float(parts[9])
        sysData["cnf_uraw"] = float(parts[10])
        sysData["cnf_usat"] = float(parts[11])
        sysData["cnf_desacc"] = float(parts[12])
    except ValueError:
        return False

    return True


def parse_kf_line(line: str) -> bool:
    """Read the elbow Kalman filter diagnostics.

    KF,time_ms,kf_on,z_deg,ang_hat,vel_hat,vel_ema,innov,gated,rejects,
    p11,p22
    """
    parts = [part.strip() for part in line.split(",")]

    if len(parts) != 12 or parts[0] != "KF":
        return False

    try:
        sysData["kf_on"] = int(parts[2])
        sysData["kf_z"] = float(parts[3])
        sysData["kf_ang"] = float(parts[4])
        sysData["kf_vel"] = float(parts[5])
        sysData["kf_ema"] = float(parts[6])
        sysData["kf_innov"] = float(parts[7])
        sysData["kf_gated"] = int(parts[8])
        sysData["kf_rej"] = int(parts[9])
        sysData["kf_p11"] = float(parts[10])
        sysData["kf_p22"] = float(parts[11])
    except ValueError:
        return False

    return True


def parse_safety_line(line: str) -> bool:
    """Read the elbow safety and drift-correction values.

    SAFETY,time_ms,lower_active,upper_active,encoder_counts,
    raw_joint,filtered_uncorrected,zero_offset,corrected_joint,corrections
    """
    parts = [part.strip() for part in line.split(",")]

    if len(parts) != 10 or parts[0] != "SAFETY":
        return False

    try:
        sysData["low_limit"] = int(parts[2])
        sysData["up_limit"] = int(parts[3])
        sysData["m2_enc"] = int(parts[4])
        sysData["raw_joint"] = float(parts[5])
        sysData["filt_joint"] = float(parts[6])
        sysData["zero_off"] = float(parts[7])
        sysData["zero_cnt"] = int(parts[9])
    except ValueError:
        return False

    return True


# =====================================================
# CSV logging
# =====================================================

# One row per STATE sample. Every column comes from the firmware's own
# values; nothing is recomputed here.
LOG_COLS = [
    ("board_time_s", "board_time_s"),
    ("selected", "selMotor"),
    ("m1_ctrl", "m1_ctrl"), ("m1_mode", "m1_mode"),
    ("m1_target_deg", "m1_target"), ("m1_angle_deg", "m1_current"),
    ("m1_error_deg", "m1_error"), ("m1_vel_deg_s", "m1Vel"),
    ("m1_desvel_deg_s", "m1TgtVel"), ("m1_pwm", "m1_pwm"),
    ("m1_pwm_signed", "m1_u_cmd"), ("m1_counts", "m1_counts"),
    ("m2_ctrl", "m2_ctrl"), ("m2_mode", "m2_mode"),
    ("m2_target_deg", "m2_target"), ("m2_angle_deg", "m2_current"),
    ("m2_error_deg", "m2_error"), ("m2_vel_deg_s", "m2Vel"),
    ("m2_desvel_deg_s", "m2TgtVel"), ("m2_desacc_deg_s2", "cnf_desacc"),
    ("m2_pwm", "m2_pwm"), ("m2_pwm_signed", "m2_u_cmd"),
    ("m2_counts", "m2_counts"),
    ("cnf_e_deg", "cnf_e"), ("cnf_edot_deg_s", "cnf_edot"),
    ("cnf_rho", "cnf_rho"), ("cnf_u_lin", "cnf_ulin"),
    ("cnf_u_nl", "cnf_unl"), ("cnf_u_ff", "cnf_uff"),
    ("cnf_u_raw", "cnf_uraw"), ("cnf_u_sat", "cnf_usat"),
    ("pi_p_term", "m2_p_term"), ("pi_i_term", "m2_i_term"),
    ("pi_vel_term", "m2_velocity_term"),
    ("pi_integral", "m2_integral_state"),
    ("u_unsat", "m2_unsaturated_output"), ("u_sat", "m2_saturated_output"),
    ("sat_state", "m2_saturation_state"),
    ("pwm_limit", "m2_active_pwm_limit"),
    ("brake", "m2_brake_active"), ("settled", "m2_settled"),
    ("coast_guard", "m2_direction_protection_active"),
    ("ctrl_dt_s", "m2_actual_dt_s"), ("long_gap", "m2_long_control_gap"),
    ("upper_angle_deg", "upAng"), ("elbow_angle_deg", "elbAng"),
    ("raw_joint_deg", "raw_joint"), ("filt_joint_deg", "filt_joint"),
    ("zero_offset_deg", "zero_off"), ("lower_limit", "low_limit"),
    ("upper_limit", "up_limit"), ("rejected_spikes", "spikeCnt"),
    ("kf_on", "kf_on"), ("kf_z_deg", "kf_z"),
    ("kf_angle_deg", "kf_ang"), ("kf_vel_deg_s", "kf_vel"),
    ("ema_vel_deg_s", "kf_ema"), ("kf_innov_deg", "kf_innov"),
    ("kf_gated", "kf_gated"), ("kf_rejects", "kf_rej"),
]


class CsvLogger:
    """Writes merged telemetry rows while logging is on."""

    def __init__(self) -> None:
        self.file = None
        self.writer = None
        self.path: Path | None = None
        self.rows = 0
        self.events: list[str] = []

    @property
    def active(self) -> bool:
        return self.writer is not None

    def start(self) -> None:
        LOG_DIR.mkdir(parents=True, exist_ok=True)
        stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        self.path = LOG_DIR / f"cnf_kf_log_{stamp}.csv"
        self.file = open(self.path, "w", newline="")
        self.writer = csv.writer(self.file)
        self.writer.writerow(
            ["pc_time_s"] + [name for name, _ in LOG_COLS] + ["events"]
        )
        self.rows = 0
        self.events = []
        print(f"Logging to {self.path}")

    def stop(self) -> None:
        if self.file is not None:
            self.file.close()
            print(f"Saved {self.rows} rows to {self.path}")
        self.file = None
        self.writer = None

    def note(self, text: str) -> None:
        """Keep controller messages (STOP, LIMIT, CTRL, ...) for the next row."""
        if self.active:
            self.events.append(text.replace(",", " "))

    def write(self) -> None:
        if not self.active:
            return
        row = [f"{time.time():.3f}"]
        for _, key in LOG_COLS:
            value = sysData.get(key, "")
            if isinstance(value, bool):
                value = int(value)
            row.append(value)
        row.append(" | ".join(self.events))
        self.events = []
        self.writer.writerow(row)
        self.rows += 1
        if self.rows % 20 == 0:
            self.file.flush()


logger = CsvLogger()


def parse_state_line(line: str) -> bool:
    """Read the compact STATE line sent by the dual-motor controller.

    The updated controller sends a matching VELOCITY line immediately before
    this line. When that message is missing, velocity is estimated from the
    change in angle divided by the change in time.
    """
    global _prevTime
    global _prevM1A
    global _prevM1T
    global _prevM2A
    global _prevM2T

    parts = [part.strip() for part in line.split(",")]

    if len(parts) != 20 or parts[0] != "STATE":
        return False

    try:
        time_s = float(parts[1]) / 1000.0
        selMotor = parts[2]

        m1_mode = parts[3]
        m1_target = float(parts[4])
        m1_current = float(parts[5])
        m1_error = float(parts[6])
        m1_pwm = int(parts[7])
        m1_u_cmd = float(parts[8])
        m1_counts = int(parts[9])

        m2_mode = parts[10]
        m2_target = float(parts[11])
        m2_current = float(parts[12])
        m2_error = float(parts[13])
        m2_pwm = int(parts[14])
        m2_u_cmd = float(parts[15])
        m2_counts = int(parts[16])

        upAng = float(parts[17])
        elbAng = float(parts[18])
        spikeCnt = int(parts[19])
    except ValueError:
        return False

    velFresh = (
        _lastVelT is not None
        and abs(_lastVelT - time_s)
        <= VEL_TOL
    )

    if not velFresh and _prevTime is not None:
        dt = time_s - _prevTime

        if MIN_DT <= dt <= MAX_DT:
            rawM1Vel = (m1_current - _prevM1A) / dt
            rawM1TgtV = (m1_target - _prevM1T) / dt
            rawM2Vel = (m2_current - _prevM2A) / dt
            rawM2TgtV = (m2_target - _prevM2T) / dt

            sysData["m1Vel"] = apply_low_pass_filter(
                float(sysData["m1Vel"]),
                rawM1Vel,
                MEAS_A,
            )
            sysData["m1TgtVel"] = apply_low_pass_filter(
                float(sysData["m1TgtVel"]),
                rawM1TgtV,
                TGT_A,
            )
            sysData["m2Vel"] = apply_low_pass_filter(
                float(sysData["m2Vel"]),
                rawM2Vel,
                MEAS_A,
            )
            sysData["m2TgtVel"] = apply_low_pass_filter(
                float(sysData["m2TgtVel"]),
                rawM2TgtV,
                TGT_A,
            )
            sysData["velocity_source"] = "Python backup calculation"

    sysData["board_time_s"] = time_s
    sysData["selMotor"] = selMotor

    sysData["m1_mode"] = m1_mode
    sysData["m1_target"] = m1_target
    sysData["m1_current"] = m1_current
    sysData["m1_error"] = m1_error
    sysData["m1_pwm"] = m1_pwm
    sysData["m1_u_cmd"] = m1_u_cmd
    sysData["m1_counts"] = m1_counts

    sysData["m2_mode"] = m2_mode
    sysData["m2_target"] = m2_target
    sysData["m2_current"] = m2_current
    sysData["m2_error"] = m2_error
    sysData["m2_pwm"] = m2_pwm
    sysData["m2_u_cmd"] = m2_u_cmd
    sysData["m2_counts"] = m2_counts

    sysData["upAng"] = upAng
    sysData["elbAng"] = elbAng
    sysData["spikeCnt"] = spikeCnt

    _prevTime = time_s
    _prevM1A = m1_current
    _prevM1T = m1_target
    _prevM2A = m2_current
    _prevM2T = m2_target

    # sysData["state_seq"] = int(sysData["state_seq"]) + 1
    # sysData["state_ok"] = int(sysData["state_ok"]) + 1

    sysData["state_seq"] += 1   # different
    sysData["state_ok"] += 1    # different

    # STATE is the last record of each telemetry burst, so every other value
    # in sysData belongs to the same 50 ms sample.
    logger.write()

    return True


def parse_serial_line(line: str) -> None:
    sysData["lines_read"] = int(sysData["lines_read"]) + 1

    if line.startswith("VELOCITY,"):
        parse_velocity_line(line)
        return

    if line.startswith("CONTROL2,"):
        parse_control2_line(line)
        return

    if line.startswith("CNF,"):
        parse_cnf_line(line)
        return

    if line.startswith("SAFETY,"):
        parse_safety_line(line)
        return

    if line.startswith("KF,"):
        parse_kf_line(line)
        return

    if line.startswith("CALIBRATION,"):
        return

    if line.startswith("STATE,"):
        if not parse_state_line(line):
            sysData["state_bad"] += 1
        return

    quatMatch = QUAT_RE.match(line)

    if quatMatch:
        label = quatMatch.group(1)
        quaternion = normalize_quaternion(
            np.array(
                [
                    float(quatMatch.group(2)),
                    float(quatMatch.group(3)),
                    float(quatMatch.group(4)),
                    float(quatMatch.group(5)),
                ]
            )
        )

        if label == "qUpperZeroed":
            sysData["upper_quaternion"] = quaternion
        elif label == "qForearmZeroed":
            sysData["forearm_quaternion"] = quaternion
        else:
            sysData["joint_quaternion"] = quaternion

        sysData["quaternion_lines_read"] = (
            int(sysData["quaternion_lines_read"]) + 1
        )
        return

    # Controller messages such as selections, stops, limits and controller
    # switches go into the log's events column.
    logger.note(line)

    if line.startswith(("STOP,", "CTRL,", "LIMIT,", "MANUAL_")):
        print(line)
    elif RAW_PRINT: # different
        print(line)


def process_serial_messages() -> None:
    while serMsgs:
        parse_serial_line(serMsgs.popleft())


# =====================================================
# 3D arm position calculation
# =====================================================

def calculate_arm_positions() -> tuple[np.ndarray, ...]:
    shoulder = np.array([0.0, 0.0, 0.0])
    base_axis = normalize_vector(IMU_AXIS)

    upDispQ = normalize_quaternion(
        multiply_quaternions(
            DISP_ROT,
            np.asarray(sysData["upper_quaternion"]),
        )
    )

    foreDispQ = normalize_quaternion(
        multiply_quaternions(
            DISP_ROT,
            np.asarray(sysData["forearm_quaternion"]),
        )
    )

    upDir = normalize_vector(
        rotate_vector_by_quaternion(
            base_axis * UP_DIR,
            upDispQ,
        )
    )

    foreDir = normalize_vector(
        rotate_vector_by_quaternion(
            base_axis * FR_DIR,
            foreDispQ,
        )
    )

    upper_imu = shoulder + SH_TO_IMU * upDir

    elbow = shoulder + (
        SH_TO_IMU + IMU_TO_ELB
    ) * upDir

    foreImu = elbow + ELB_TO_IMU * foreDir

    hand = elbow + (
        ELB_TO_IMU + IMU_TO_HND
    ) * foreDir

    return shoulder, upper_imu, elbow, foreImu, hand


# =====================================================
# Main visualizer
# =====================================================

def main() -> None:
    global ctrlSer

    ctrlSer = open_serial_port(SER_PORT, BAUD_RATE)

    if ctrlSer is None:
        return

    serThread = threading.Thread(
        target=read_serial_lines,
        args=(ctrlSer,),
        daemon=True,
    )
    serThread.start()

    # Three time plots remain. The narrower left column makes the 3D arm smaller.
    figure = plt.figure(figsize=WIN_SIZE)

    grid = figure.add_gridspec(
        4,
        2,
        width_ratios=[ARM_W, GRAPH_W],
        height_ratios=[1.0, 1.0, 1.0, 1.0],
        wspace=0.32,
        hspace=0.75,
    )

    arm_axis = figure.add_subplot(grid[:, 0], projection="3d")
    angle_axis = figure.add_subplot(grid[0, 1])
    velAxis = figure.add_subplot(grid[1, 1])
    pwm_axis = figure.add_subplot(grid[2, 1])
    cnf_axis = figure.add_subplot(grid[3, 1])
    rho_axis = cnf_axis.twinx()

    figure.subplots_adjust(
        left=0.04,
        right=0.97,
        top=0.96,
        bottom=0.11,
    )

    # Separate history is kept for both motors.
    timeHist: deque[float] = deque(maxlen=HIST_N)

    m1AngHist: deque[float] = deque(maxlen=HIST_N)
    m1TgtHist: deque[float] = deque(maxlen=HIST_N)
    m2AngHist: deque[float] = deque(maxlen=HIST_N)
    m2TgtHist: deque[float] = deque(maxlen=HIST_N)

    m1VHist: deque[float] = deque(maxlen=HIST_N)
    m1TVHist: deque[float] = deque(maxlen=HIST_N)
    m2VHist: deque[float] = deque(maxlen=HIST_N)
    m2TVHist: deque[float] = deque(maxlen=HIST_N)
    m2KfVHist: deque[float] = deque(maxlen=HIST_N)

    m1PwmHist: deque[float] = deque(maxlen=HIST_N)
    m2PwmHist: deque[float] = deque(maxlen=HIST_N)

    # Motor 2 CNF terms in controller units, plus rho.
    uLinHist: deque[float] = deque(maxlen=HIST_N)
    uNlHist: deque[float] = deque(maxlen=HIST_N)
    uSatHist: deque[float] = deque(maxlen=HIST_N)
    rhoHist: deque[float] = deque(maxlen=HIST_N)

    start_time = time.monotonic()
    lastSeq = 0  # different

    # ---------------------
    # 3D arm panel
    # ---------------------

    armLen = (
        SH_TO_IMU
        + IMU_TO_ELB
        + ELB_TO_IMU
        + IMU_TO_HND
    )
    axis_limit = armLen + 0.10

    arm_axis.set_xlim(-axis_limit, axis_limit)
    arm_axis.set_ylim(-axis_limit, axis_limit)
    arm_axis.set_zlim(-axis_limit, axis_limit)
    arm_axis.set_xlabel("X", fontsize=8)
    arm_axis.set_ylabel("Y", fontsize=8)
    arm_axis.set_zlabel("Z", fontsize=8)
    arm_axis.set_title("3D Arm Orientation From IMUs", fontsize=11, pad=8)
    arm_axis.tick_params(axis="both", which="major", labelsize=7)

    try:
        arm_axis.set_box_aspect([1, 1, 1])
    except Exception:
        pass

    shoulder, upper_imu, elbow, foreImu, hand = (
        calculate_arm_positions()
    )

    shDot, = arm_axis.plot(
        [shoulder[0]],
        [shoulder[1]],
        [shoulder[2]],
        "o",
        markersize=7,
        label="Shoulder",
    )

    upImuDot, = arm_axis.plot(
        [upper_imu[0]],
        [upper_imu[1]],
        [upper_imu[2]],
        "^",
        markersize=6,
        label="Upper IMU / Motor 1",
    )

    elbow_dot, = arm_axis.plot(
        [elbow[0]],
        [elbow[1]],
        [elbow[2]],
        "o",
        markersize=7,
        label="Elbow",
    )

    foreDot, = arm_axis.plot(
        [foreImu[0]],
        [foreImu[1]],
        [foreImu[2]],
        "^",
        markersize=6,
        label="Forearm IMU / Motor 2",
    )

    hand_dot, = arm_axis.plot(
        [hand[0]],
        [hand[1]],
        [hand[2]],
        "o",
        markersize=7,
        label="Hand",
    )

    upArmLine, = arm_axis.plot(
        [shoulder[0], elbow[0]],
        [shoulder[1], elbow[1]],
        [shoulder[2], elbow[2]],
        linewidth=3,
        label="Motor 1 segment",
    )

    foreLine, = arm_axis.plot(
        [elbow[0], hand[0]],
        [elbow[1], hand[1]],
        [elbow[2], hand[2]],
        linewidth=3,
        label="Motor 2 segment",
    )

    # ---------------------
    # Graph 1: angles versus time
    # ---------------------

    m1AngLine, = angle_axis.plot(
        [],
        [],
        linewidth=2,
        color=M1_COLOR,
        label="M1 current",
    )
    m1TgtLine, = angle_axis.plot(
        [],
        [],
        linewidth=1.5,
        linestyle="--",
        color=M1_COLOR,
        label="M1 target",
    )
    m2AngLine, = angle_axis.plot(
        [],
        [],
        linewidth=2,
        color=M2_COLOR,
        label="M2 current",
    )
    m2TgtLine, = angle_axis.plot(
        [],
        [],
        linewidth=1.5,
        linestyle="--",
        color=M2_COLOR,
        label="M2 target",
    )

    angle_axis.set_title("Output θ(t): Motor Angles vs Time", fontsize=10)
    angle_axis.set_xlabel("Time t (s)", fontsize=8)
    angle_axis.set_ylabel("Angle θ(t) (degrees)", fontsize=8)
    angle_axis.grid(True, alpha=0.3)
    angle_axis.set_xlim(0.0, 1.0)
    angle_axis.set_ylim(-5, 120) # naz_edit from 95 to 120
    angle_axis.legend(loc="upper right", fontsize=7, ncol=2)


    # ---------------------
    # Graph 2: angular velocity versus time
    # ---------------------

    m1VLine, = velAxis.plot(
        [],
        [],
        linewidth=2,
        color=M1_COLOR,
        label="M1 measured velocity",
    )
    m1TVLine, = velAxis.plot(
        [],
        [],
        linewidth=1.5,
        linestyle="--",
        color=M1_COLOR,
        label="M1 desired velocity",
    )
    m2VLine, = velAxis.plot(
        [],
        [],
        linewidth=2,
        color=M2_COLOR,
        label="M2 measured velocity",
    )
    m2TVLine, = velAxis.plot(
        [],
        [],
        linewidth=1.5,
        linestyle="--",
        color=M2_COLOR,
        label="M2 desired velocity",
    )
    # Kalman velocity, drawn whether or not the controller uses it, so it can
    # be compared with the EMA velocity live.
    m2KfVLine, = velAxis.plot(
        [],
        [],
        linewidth=1.2,
        linestyle=":",
        color="tab:green",
        label="M2 Kalman velocity",
    )

    velAxis.axhline(0.0, linewidth=1, alpha=0.5)
    velAxis.set_title(
        "Angular Velocity: Measured vs Desired",
        fontsize=10,
    )
    velAxis.set_xlabel("Time t (s)", fontsize=8)
    velAxis.set_ylabel("Velocity (degrees/s)", fontsize=8)
    velAxis.grid(True, alpha=0.3)
    velAxis.set_xlim(0.0, 1.0)
    velAxis.set_ylim(-30.0, 30.0)
    velAxis.legend(loc="upper right", fontsize=7, ncol=2)

    # ---------------------
    # Graph 3: signed PWM versus time
    # ---------------------

    m1PwmLine, = pwm_axis.plot(
        [],
        [],
        linewidth=2,
        color=M1_COLOR,
        label="M1 u(t)",
    )
    m2PwmLine, = pwm_axis.plot(
        [],
        [],
        linewidth=2,
        color=M2_COLOR,
        label="M2 u(t)",
    )

    pwm_axis.set_title(
        "Input u(t): Signed PWM Command vs Time",
        fontsize=10,
    )
    pwm_axis.set_xlabel("Time t (s)", fontsize=8)
    pwm_axis.set_ylabel("Signed PWM command", fontsize=8)
    pwm_axis.grid(True, alpha=0.3)
    pwm_axis.set_xlim(0.0, 1.0)
    pwm_axis.set_ylim(-260, 260)
    pwm_axis.legend(loc="upper right", fontsize=7)

    # ---------------------
    # Graph 4: Motor 2 CNF terms versus time
    # ---------------------

    uLinLine, = cnf_axis.plot(
        [], [], linewidth=1.5, color="tab:green", label="u_lin (linear)",
    )
    uNlLine, = cnf_axis.plot(
        [], [], linewidth=1.5, color="tab:purple", label="u_nl (nonlinear)",
    )
    uSatLine, = cnf_axis.plot(
        [], [], linewidth=2, color="black", label="u_sat (sent)",
    )
    rhoLine, = rho_axis.plot(
        [], [], linewidth=1.2, linestyle=":", color="tab:red", label="rho",
    )

    cnf_axis.axhline(U_FULL, linewidth=0.8, linestyle="--", alpha=0.4)
    cnf_axis.axhline(-U_FULL, linewidth=0.8, linestyle="--", alpha=0.4)
    cnf_axis.set_title(
        "M2 CNF Terms (controller units) and rho(e)", fontsize=10,
    )
    cnf_axis.set_xlabel("Time t (s)", fontsize=8)
    cnf_axis.set_ylabel("u (units, +/-20 = full)", fontsize=8)
    rho_axis.set_ylabel("rho", fontsize=8, color="tab:red")
    cnf_axis.grid(True, alpha=0.3)
    cnf_axis.set_xlim(0.0, 1.0)
    cnf_axis.set_ylim(-1.5 * U_FULL, 1.5 * U_FULL)
    rho_axis.set_ylim(0.0, 50.0)
    cnf_axis.legend(
        handles=[uLinLine, uNlLine, uSatLine, rhoLine],
        loc="upper right", fontsize=7, ncol=4,
    )

    # Small status area at the bottom of the window.
    statText = figure.text(
        0.02,
        0.005,
        "",
        transform=figure.transFigure,
        verticalalignment="bottom",
        fontsize=7,
    )

    def reset_plot_history() -> None:
        nonlocal start_time, lastSeq

        timeHist.clear()

        m1AngHist.clear()
        m1TgtHist.clear()
        m2AngHist.clear()
        m2TgtHist.clear()

        m1VHist.clear()
        m1TVHist.clear()
        m2VHist.clear()
        m2TVHist.clear()
        m2KfVHist.clear()

        m1PwmHist.clear()
        m2PwmHist.clear()

        uLinHist.clear()
        uNlHist.clear()
        uSatHist.clear()
        rhoHist.clear()

        start_time = time.monotonic()
        lastSeq = int(sysData["state_seq"])

        for line in (
            m1AngLine,
            m1TgtLine,
            m2AngLine,
            m2TgtLine,
            m1VLine,
            m1TVLine,
            m2VLine,
            m2TVLine,
            m2KfVLine,
            m1PwmLine,
            m2PwmLine,
            uLinLine,
            uNlLine,
            uSatLine,
            rhoLine,
        ):
            line.set_data([], [])

        angle_axis.set_xlim(0.0, 1.0)
        velAxis.set_xlim(0.0, 1.0)
        velAxis.set_ylim(-30.0, 30.0)
        pwm_axis.set_xlim(0.0, 1.0)
        cnf_axis.set_xlim(0.0, 1.0)

    def handle_key_press(event) -> None:
        if event.key is None:
            return

        key = event.key.lower()
        print(f"Key pressed: {key}")

        if key in [str(number) for number in range(10)]:
            send_serial_command(key)

        elif key == "j":
            send_serial_command("j")

        elif key == "k":
            send_serial_command("k")

        elif key == "x":
            send_serial_command("x")

        elif key in ["left", "a"]:
            # Both the left arrow and the A key request reverse/down movement.
            # A one-letter command is more reliable than sending an ANSI
            # arrow-key code through the serial port.
            send_serial_command("a")
            print("Manual reverse/down command sent to selected motor.")

        elif key in ["right", "d"]:
            # Both the right arrow and the D key request forward/up movement.
            send_serial_command("d")
            print("Manual forward/up command sent to selected motor.")

        elif key in ["s", "space", "p", "e"]:
            send_serial_command("s")

        elif key == "r":
            send_serial_command("r")

        elif key == "m":
            send_serial_command("m")

        elif key == "n":
            # Switch the selected motor between PI and CNF (motor stops first).
            send_serial_command("n")

        elif key == "f":
            # Motor 2 uses the Kalman filter estimates on/off (motor stops first).
            send_serial_command("f")

        elif key == "l":
            if logger.active:
                logger.stop()
            else:
                logger.start()

        elif key == "c":
            clear_live_values()
            print("Live values cleared.")

        elif key == "g":
            reset_plot_history()
            print("Graph history reset.")

        elif key == "q":
            logger.stop()
            stopProg.set()
            plt.close(figure)

    figure.canvas.mpl_connect("key_press_event", handle_key_press)

    def update_plot(_frame):
        nonlocal lastSeq # different

        process_serial_messages()

        # Update the 3D arm using the newest IMU quaternions.
        shoulder, upper_imu, elbow, foreImu, hand = (
            calculate_arm_positions()
        )

        points = [shoulder, upper_imu, elbow, foreImu, hand]
        dots = [
            shDot,
            upImuDot,
            elbow_dot,
            foreDot,
            hand_dot,
        ]

        for dot, point in zip(dots, points):
            dot.set_data([point[0]], [point[1]])
            dot.set_3d_properties([point[2]])

        upArmLine.set_data(
            [shoulder[0], elbow[0]],
            [shoulder[1], elbow[1]],
        )
        upArmLine.set_3d_properties(
            [shoulder[2], elbow[2]]
        )

        foreLine.set_data(
            [elbow[0], hand[0]],
            [elbow[1], hand[1]],
        )
        foreLine.set_3d_properties(
            [elbow[2], hand[2]]
        )

        stateSeq = int(sysData["state_seq"]) # different

        if stateSeq != lastSeq: # different
            lastSeq = stateSeq  # different

            runTime = time.monotonic() - start_time

            m1_current = float(sysData["m1_current"])
            m1_target = float(sysData["m1_target"])
            m1Pwm = float(sysData["m1_u_cmd"])
            m1Vel = float(sysData["m1Vel"])
            m1TgtVel = float(sysData["m1TgtVel"])

            m2_current = float(sysData["m2_current"])
            m2_target = float(sysData["m2_target"])
            m2Pwm = float(sysData["m2_u_cmd"])
            m2Vel = float(sysData["m2Vel"])
            m2TgtVel = float(sysData["m2TgtVel"])

            timeHist.append(runTime)

            m1AngHist.append(m1_current)
            m1TgtHist.append(m1_target)
            m2AngHist.append(m2_current)
            m2TgtHist.append(m2_target)

            m1VHist.append(m1Vel)
            m1TVHist.append(m1TgtVel)
            m2VHist.append(m2Vel)
            m2TVHist.append(m2TgtVel)
            m2KfVHist.append(float(sysData["kf_vel"]))

            m1PwmHist.append(m1Pwm)
            m2PwmHist.append(m2Pwm)

            uLinHist.append(float(sysData["cnf_ulin"]))
            uNlHist.append(float(sysData["cnf_unl"]))
            uSatHist.append(float(sysData["m2_saturated_output"]))
            rhoHist.append(float(sysData["cnf_rho"]))

        # Graph 1: current and target angles.
        m1AngLine.set_data(timeHist, m1AngHist)
        m1TgtLine.set_data(timeHist, m1TgtHist)
        m2AngLine.set_data(timeHist, m2AngHist)
        m2TgtLine.set_data(timeHist, m2TgtHist)

        # Graph 2: target and measured velocity.
        m1VLine.set_data(timeHist, m1VHist)
        m1TVLine.set_data(
            timeHist,
            m1TVHist,
        )
        m2VLine.set_data(timeHist, m2VHist)
        m2TVLine.set_data(
            timeHist,
            m2TVHist,
        )
        m2KfVLine.set_data(timeHist, m2KfVHist)

        # Graph 3: signed PWM command.
        m1PwmLine.set_data(timeHist, m1PwmHist)
        m2PwmLine.set_data(timeHist, m2PwmHist)

        # Graph 4: CNF terms. u_lin is clipped to the plot so a large
        # saturated linear command does not flatten the other lines.
        uLinLine.set_data(timeHist, uLinHist)
        uNlLine.set_data(timeHist, uNlHist)
        uSatLine.set_data(timeHist, uSatHist)
        rhoLine.set_data(timeHist, rhoHist)

        if timeHist:
            left_time = timeHist[0]
            right_time = max(left_time + 1.0, timeHist[-1] + 0.5)

            angle_axis.set_xlim(left_time, right_time)
            velAxis.set_xlim(left_time, right_time)
            pwm_axis.set_xlim(left_time, right_time)
            cnf_axis.set_xlim(left_time, right_time)

        if rhoHist:
            rho_axis.set_ylim(0.0, max(10.0, 1.15 * max(rhoHist)))

        velVals = (
            list(m1VHist)
            + list(m1TVHist)
            + list(m2VHist)
            + list(m2TVHist)
            + list(m2KfVHist)
        )
        if velVals:
            velLow = min(velVals)
            velHigh = max(velVals)
            velSpan = max(velHigh - velLow, 20.0)
            velCtr = 0.5 * (velLow + velHigh)
            velMarg = 0.12 * velSpan
            velAxis.set_ylim(
                velCtr - 0.5 * velSpan - velMarg,
                velCtr + 0.5 * velSpan + velMarg,
            )

        statLines = [
            (
                "Keys: j select M1 | k select M2 | left/a right/d manual | "
                "0-9 target | x oscillation | s/space stop | r zero | "
                "g reset | n PI/CNF | f Kalman | l log | q quit"
            ),
            (
                f"Controllers: M1 {sysData['m1_ctrl']}, M2 {sysData['m2_ctrl']} | "
                f"M2 CNF e {float(sysData['cnf_e']):.1f}°, rho "
                f"{float(sysData['cnf_rho']):.1f}, u_lin "
                f"{float(sysData['cnf_ulin']):.1f}, u_nl "
                f"{float(sysData['cnf_unl']):.1f}, u_sent "
                f"{float(sysData['m2_saturated_output']):.1f} | "
                + (
                    f"LOGGING {logger.rows} rows -> {logger.path.name}"
                    if logger.active and logger.path is not None
                    else "Logging off (press l)"
                )
            ),
            (
                f"Selected: {sysData['selMotor']} | "
                f"M1 {sysData['m1_mode']}: target "
                f"{float(sysData['m1_target']):.1f}°, current "
                f"{float(sysData['m1_current']):.1f}°, error "
                f"{float(sysData['m1_error']):.1f}°, velocity "
                f"{float(sysData['m1Vel']):.2f}°/s, desired "
                f"{float(sysData['m1TgtVel']):.2f}°/s, PWM "
                f"{float(sysData['m1_u_cmd']):.0f}, counts "
                f"{sysData['m1_counts']}"
            ),
            (
                f"M2 {sysData['m2_mode']}: target "
                f"{float(sysData['m2_target']):.1f}°, current "
                f"{float(sysData['m2_current']):.1f}°, error "
                f"{float(sysData['m2_error']):.1f}°, velocity "
                f"{float(sysData['m2Vel']):.2f}°/s, desired "
                f"{float(sysData['m2TgtVel']):.2f}°/s, PWM "
                f"{float(sysData['m2_u_cmd']):.0f}, counts "
                f"{sysData['m2_counts']} | Velocity source: "
                f"{sysData['velocity_source']} | Rejected spikes: "
                f"{sysData['spikeCnt']}"
            ),
            (
                f"M2 velocity used: "
                f"{'KALMAN' if int(sysData['kf_on']) else 'EMA (old)'} | "
                f"Kalman {float(sysData['kf_vel']):.1f}°/s vs EMA "
                f"{float(sysData['kf_ema']):.1f}°/s | innovation "
                f"{float(sysData['kf_innov']):.2f}° | KF rejected readings "
                f"{sysData['kf_rej']}"
            ),
           
        ]

        statText.set_text("\n".join(statLines))

        return (
            *dots,
            upArmLine,
            foreLine,
            m1AngLine,
            m1TgtLine,
            m2AngLine,
            m2TgtLine,
            m1VLine,
            m1TVLine,
            m2VLine,
            m2TVLine,
            m2KfVLine,
            m1PwmLine,
            m2PwmLine,
            uLinLine,
            uNlLine,
            uSatLine,
            rhoLine,
            statText,
        )

    visAnim = animation.FuncAnimation(
        figure,
        update_plot,
        interval=ANIM_MS,
        blit=False,
        cache_frame_data=False,
    )

    # Keep a reference so Python does not delete the animation object.
    figure._visualizer_animation = visAnim

    try:
        plt.show()
    finally:
        logger.stop()
        stopProg.set()


if __name__ == "__main__":
    main()
