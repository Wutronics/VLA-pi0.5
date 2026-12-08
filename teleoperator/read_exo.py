#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
外骨骼数据读取器

提供:
  action:    外骨骼→机器人 14维目标关节角
  joystick:  左右摇杆 [L_ax, L_ay, L_tr, R_ax, R_ay, R_tr]
  button:    左右按钮 [L_B0..3, R_B0..3]  (0=按下)
  red_button: 左或右手红色按钮是否按下 (bool)
"""

import sys
from pathlib import Path
import numpy as np
SDK_DIR = Path(__file__).resolve().parent / "qnbot_sdk_v1.2"
sys.path.insert(0, str(SDK_DIR))
from qnbot_sdk import QnbotClient, TelemetrySnapshot
try:
    from .serial_port import check_serial_access, select_serial_port
except ImportError:  # direct execution through teleoperator/main.py
    from serial_port import check_serial_access, select_serial_port
import yaml
import time
from threading import Lock
# ===== 符号转换：外骨骼 → 机器人 =====
# 外骨骼左臂正方向: 前伸(-) 外展(-) 外旋(+) 肘展开(-) 小臂外旋(-)  腕关节屈(-)  腕关节外展(-)
# 外骨骼右臂正方向: 前伸(+) 外展(+) 外旋(-) 肘展开(-) 小臂外旋(+)  腕关节屈(-)  腕关节外展(+)

# S1机器人左臂正方向: 前伸(-) 外展(+) 外旋(+) 肘展开(+) 小臂外旋(+)腕关节屈(-)  腕关节外展(+)
# S1机器人右臂正方向: 前伸(-) 外展(-) 外旋(-) 肘展开(+) 小臂外旋(-)腕关节屈(-)  腕关节外展(-)
# SIGN_FLIP_LEFT = [1, -1, 1, -1, -1, 1, -1]   # 肩俯仰, 肩横滚, 肩偏航, 肘, 小臂旋转, 腕俯仰, 腕横滚
# SIGN_FLIP_RIGHT = [-1, -1, 1, -1, -1, 1, -1]

# 轮臂机器人左臂正方向： 前伸(+) 外展(+) 外旋(+) 肘展开(+) 小臂外旋(+) 腕关节屈(-)  腕关节外展(+)
# 轮臂机器人左臂正方向： 前伸(+) 外展(+) 外旋(-) 肘展开(+) 小臂外旋(-) 腕关节屈(-)  腕关节外展(-)
# SIGN_FLIP 的逆等于自身, 因为每个元素是 ±1

# SIGN_FLIP_LEFT = [-1, -1, 1, -1, -1, 1, -1]   # 肩俯仰, 肩横滚, 肩偏航, 肘, 小臂旋转, 腕俯仰, 腕横滚
# SIGN_FLIP_RIGHT = [1, 1, 1, -1, -1, 1, -1]

# # 处理流程: (raw - 外骨骼系偏移) × SIGN_FLIP → 机器人坐标系输出
# # ZERO_OFFSETS_LEFT =  [2,   1.57, 0, -1.57, 0, 0, 0]
# # ZERO_OFFSETS_RIGHT = [-2, -1.57, 0, -1.57, 0, 0, 0]

# ZERO_OFFSETS_LEFT =  [2,  1.57, 0, -1.57, 0, 0, 0 ]
# ZERO_OFFSETS_RIGHT = [-2,  -1.57, 0, -1.57, 0, 0, 0]

# NUM_JOINTS = 7 * 2  # 14 (左右各7关节)
# RED_BUTTON = 0x0002

# ====================== 新增：关节限位【单位：弧度】======================
# 顺序：左臂7关节[0~6] → 右臂7关节[7~13]
# 格式 [[joint0_min, joint0_max], [joint1_min, joint1_max], ...]
# !!!请你根据机器人实际硬件限位修改下面数值!!!


def decode_buttons(left_mask: int, right_mask: int) -> np.ndarray:
    """Return L_B0..L_B3, R_B0..R_B3 with 1 meaning pressed."""
    return np.array(
        [1 - ((mask >> bit) & 1) for mask in (left_mask, right_mask) for bit in range(4)],
        dtype=np.int64,
    )


def red_button_pressed(left_mask: int, right_mask: int, red_mask: int) -> bool:
    """Accept the same red-button bit on either exoskeleton hand."""
    return (left_mask & red_mask) == 0 or (right_mask & red_mask) == 0


class ButtonEdgeLatch:
    """Latch active-low button press edges between slower recorder ticks."""

    def __init__(self) -> None:
        self._previous = np.zeros(8, dtype=np.int64)
        self._pending = np.zeros(8, dtype=np.int64)
        self._initialized = False

    def update(self, left_mask: int, right_mask: int) -> None:
        current = decode_buttons(left_mask, right_mask)
        if not self._initialized:
            # The first packet establishes the button baseline. A button
            # already held during a USB reconnect must not start a recording.
            self._previous = current
            self._initialized = True
            return
        self._pending = np.maximum(self._pending, (current == 1) & (self._previous == 0))
        self._previous = current

    def consume(self) -> np.ndarray:
        events = self._pending.copy()
        self._pending.fill(0)
        return events


class ExoReader:

    def __init__(self, exo_cfg: dict):
        # 从配置加载参数
        self.port = select_serial_port(str(exo_cfg.get("port", "auto")))
        self.baudrate = exo_cfg["baudrate"]
        self.RED_BUTTON = exo_cfg["red_button_mask"]

        self.SIGN_FLIP_LEFT = np.array(exo_cfg["sign_flip_left"], dtype=np.float32)
        self.SIGN_FLIP_RIGHT = np.array(exo_cfg["sign_flip_right"], dtype=np.float32)
        self.ZERO_OFFSETS_LEFT = np.array(exo_cfg["zero_offsets_left"], dtype=np.float32)
        self.ZERO_OFFSETS_RIGHT = np.array(exo_cfg["zero_offsets_right"], dtype=np.float32)
        self.CLIP_ACTIONS = bool(exo_cfg.get("clip_actions", True))


        joint_limits = exo_cfg["joint_limits"]
        self.JOINT_MIN = np.array([lim[0] for lim in joint_limits], dtype=np.float32)
        self.JOINT_MAX = np.array([lim[1] for lim in joint_limits], dtype=np.float32)
        # 加载配置之后追加
        print("==== ExoReader 加载配置参数 ====")
        print(f"port: {self.port}")
        print(f"baudrate: {self.baudrate}")
        print(f"RED_BUTTON mask: {hex(self.RED_BUTTON)}")
        print(f"SIGN_FLIP_LEFT: {self.SIGN_FLIP_LEFT}")
        print(f"SIGN_FLIP_RIGHT: {self.SIGN_FLIP_RIGHT}")
        print(f"ZERO_OFFSETS_LEFT: {self.ZERO_OFFSETS_LEFT}")
        print(f"ZERO_OFFSETS_RIGHT: {self.ZERO_OFFSETS_RIGHT}")
        print(f"JOINT_MIN:\n{self.JOINT_MIN}")
        print(f"JOINT_MAX:\n{self.JOINT_MAX}")
        print("================================\n")

        self._client = None
        self._latest = None
        self._last_received_monotonic = None
        self._stale_timeout_s = float(exo_cfg.get("stale_timeout_s", 0.75))
        if not np.isfinite(self._stale_timeout_s) or self._stale_timeout_s <= 0:
            raise ValueError("exo.stale_timeout_s must be finite and positive")
        self._telemetry_lock = Lock()
        self._button_edges = ButtonEdgeLatch()


    def open(self):
        check_serial_access(self.port)
        self._client = QnbotClient(port=self.port, baudrate=self.baudrate)

        def _cb(snap: TelemetrySnapshot):
            with self._telemetry_lock:
                self._latest = snap
                self._last_received_monotonic = time.monotonic()
                self._button_edges.update(
                    int(snap.joystick_left[2]), int(snap.joystick_right[2])
                )

        self._client.register_telemetry_callback(_cb)
        self._client.start()
        return True

    def read(self) -> dict | None:
        """读取最新一帧外骨骼数据, 返回 None 表示还没数据."""
        with self._telemetry_lock:
            snap = self._latest
            received = self._last_received_monotonic
            if received is None or time.monotonic() - received > self._stale_timeout_s:
                self._button_edges.consume()
                return None
            button_press_event = self._button_edges.consume()
        if snap is None:
            return None

        # Preserve vendor encoder coordinates for URDF forward kinematics.
        # ``action`` below has legacy robot-mapping offsets/signs applied and
        # must not be used as an Exo Std model input.
        # The Qnbot transport carries eight encoder channels per side, while
        # the articulated arm model and robot mapping use joints 0..6.  Keep
        # the auxiliary eighth channel out of Cartesian FK inputs.
        raw_left = np.asarray(snap.arm_joint_left_rad[:7], dtype=np.float32)
        raw_right = np.asarray(snap.arm_joint_right_rad[:7], dtype=np.float32)

        # action: 外骨骼 → 机器人
        left = np.array([
            (snap.arm_joint_left_rad[i] - self.ZERO_OFFSETS_LEFT[i]) * self.SIGN_FLIP_LEFT[i]
            for i in range(7)
        ], dtype=np.float32)
        right = np.array([
            (snap.arm_joint_right_rad[i] - self.ZERO_OFFSETS_RIGHT[i]) * self.SIGN_FLIP_RIGHT[i]
            for i in range(7)
        ], dtype=np.float32)

        action = np.concatenate([left, right])
        if self.CLIP_ACTIONS:
            action = np.clip(action, self.JOINT_MIN, self.JOINT_MAX)

        # joystick
        joystick = np.array([
            snap.joystick_left[0], snap.joystick_left[1], snap.joystick_left[3],
            snap.joystick_right[0], snap.joystick_right[1], snap.joystick_right[3],
        ], dtype=np.float32)

        # button (按下=1, 松开=0)
        left_button_mask = int(snap.joystick_left[2])
        right_button_mask = int(snap.joystick_right[2])
        button = decode_buttons(left_button_mask, right_button_mask)

        # Red B1 on either hand toggles teleoperation.
        red = red_button_pressed(left_button_mask, right_button_mask, self.RED_BUTTON)

        return {
            "action": action,
            "raw_left_joint_rad": raw_left,
            "raw_right_joint_rad": raw_right,
            "joystick": joystick,
            "button": button,
            "red_button": red,
            # Keep the wearable's source time and raw IMU payload available
            # for Cartesian calibration.  The vendor SDK does not document a
            # quaternion component order here, so these values are
            # deliberately named ``*_raw`` and are not used for control.
            "source_timestamp_s": float(snap.timestamp),
            "telemetry_format_version": int(snap.format_version),
            "torso_quat_raw": np.asarray(snap.torso_quat, dtype=np.float32),
            "extra_quat_raw": np.asarray(snap.extra_quat, dtype=np.float32),
            # Press edges are captured at telemetry rate and consumed once by
            # the recorder, so short physical button presses cannot be lost
            # when its control loop runs at a lower frequency.
            "button_press_event": button_press_event,
            "red_button_event": bool(button_press_event[1] or button_press_event[5]),
        }

    def telemetry_age_s(self) -> float:
        with self._telemetry_lock:
            received = self._last_received_monotonic
        return float("inf") if received is None else time.monotonic() - received

    def close(self):
        if self._client:
            self._client.stop()


def load_config(config_path: str) -> dict:
    cfg_file = Path(config_path)
    if not cfg_file.exists():
        raise FileNotFoundError(f"配置文件不存在: {cfg_file.resolve()}")
    with open(cfg_file, "r", encoding="utf-8") as f:
        config = yaml.safe_load(f)
    print(f"✅ 加载配置：{cfg_file.resolve()}")
    return config

def joystick_to_vel(raw_x: int, raw_y: int, dead_zone: int = 60):
    """
    外骨骼摇杆原始坐标 -> 底盘线速度v(m/s)、角速度w(rad/s)
    :param raw_x: 摇杆X轴读数
    :param raw_y: 摇杆Y轴读数
    :param dead_zone: 摇杆死区阈值，消除中位漂移抖动
    :return: (v, w)
        v: 线速度  [-1.25, 1.25]，正值前进，负值后退
        w: 角速度 [-1.05, 1.05]，正值左转，负值右转
    """
    # 摇杆标定参数
    X_MID = 2031
    Y_MID = 2032
    # X轴：左最大偏移、右最大偏移
    X_POS_MAX = 3755 - X_MID    # 1724 向左
    X_NEG_MAX = 248 - X_MID    # -1783 向右
    # Y轴：上最大偏移、下最大偏移
    Y_POS_MAX = 3848 - Y_MID   # 1816 向上(前进)
    Y_NEG_MAX = 248 - Y_MID    # -1784 向下(后退)

    V_MAX = 0.5
    W_MAX = 0.5

    dx = raw_x - X_MID
    dy = raw_y - Y_MID

    # 死区过滤
    if abs(dx) < dead_zone:
        dx = 0
    if abs(dy) < dead_zone:
        dy = 0

    # 映射线速度 v
    if dy >= 0:
        v = dy / Y_POS_MAX * V_MAX
    else:
        v = dy / abs(Y_NEG_MAX) * V_MAX

    # 映射角速度 w
    if dx >= 0:
        w = dx / X_POS_MAX * W_MAX
    else:
        w = dx / abs(X_NEG_MAX) * W_MAX

    # 限幅保护（防止极值溢出）
    v = max(min(v, V_MAX), -V_MAX)
    w = max(min(w, W_MAX), -W_MAX)

    return v, w

if __name__ == "__main__":
    config = load_config("config/config.yaml")
    recorder = ExoReader(config["exo"])
    recorder.open()

    while True:
        state = recorder.read()
        if state is not None:
            v, w = joystick_to_vel(state["joystick"][0], state["joystick"][1])
            print(f"state is {state}")
            print(f"v is {v}, w is {w}")
        time.sleep(2)
    recorder.close()
