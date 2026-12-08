#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
外骨骼遥操作+数据集录制
主线程：状态机、按钮检测、机器人运动下发
录制子线程：独立完成传感器采集、图像读取、add_frame，自主控制录制帧率
"""

import argparse
from collections import deque
from datetime import datetime
import shutil
import signal
import sys
import time
import threading
from pathlib import Path
import yaml
from lerobot.datasets.lerobot_dataset import LeRobotDataset
try:
    from .read_exo import ExoReader
    from .robot_base import BaseRobotController
except ImportError:  # direct execution through teleoperator/main.py
    from read_exo import ExoReader
    from robot_base import BaseRobotController
import numpy as np
REPO_ROOT = Path(__file__).resolve().parents[1]
if str(REPO_ROOT) not in sys.path:
    sys.path.insert(0, str(REPO_ROOT))
from src.robots.d3 import SafetyViolation

try:  # Supports both `python teleoperator/main.py` and `python -m teleoperator.main`.
    from dashboard.camera_broker import CameraBroker, CameraSpec
    from dashboard.telemetry import TelemetryPublisher
except ImportError:  # pragma: no cover - module execution path
    from teleoperator.dashboard.camera_broker import CameraBroker, CameraSpec
    from teleoperator.dashboard.telemetry import TelemetryPublisher


def create_robot_controller(robot_cfg: dict) -> BaseRobotController:
    robot_type = robot_cfg["type"]
    if robot_type == "xoip":
        try:
            from .robot_impl.xoip_robot import XoipRobotController
        except ImportError:
            from robot_impl.xoip_robot import XoipRobotController
        return XoipRobotController(robot_cfg)
    # 后续扩展示例
    elif robot_type == "gr3":
        try:
            from .robot_impl.gr3_robot import Gr3RobotController
        except ImportError:
            from robot_impl.gr3_robot import Gr3RobotController
        return Gr3RobotController(robot_cfg)
    elif robot_type == "d3_right":
        try:
            from .robot_impl.d3_right_robot import D3RightArmController
        except ImportError:
            from robot_impl.d3_right_robot import D3RightArmController
        return D3RightArmController(robot_cfg)
    # elif robot_type == "can":
    #     return CanRobotController(robot_cfg)
    else:
        raise ValueError(f"不支持的机器人类型: {robot_type}")


class ExoTeleopRecorder:
    # 内部状态枚举
    class State:
        IDLE = "IDLE"           # 未归位
        HOME = "HOME"           # 归位完成
        TELEOP = "TELEOP"       # 遥操作开启
        RECORDING = "RECORDING" # 遥操作+录制
        RETURNING = "RETURNING" # 保存后自动回准备位

    def __init__(self, config_path: str = "config/config.yaml"):
        # 加载配置
        self.config = self._load_config(config_path)
        # 缓存名称列表
        self.name_library = self.config["name_lists"]
        self.feature_specs = self.config["feature_specs"]
        # ========== 配置参数 ==========
        self.DATASET_NAME = self.config["DATASET_NAME"]
        self.OUTPUT_ROOT = self.config["OUTPUT_ROOT"]
        self.FPS = self.config["FPS"]
        self.NUM_JOINTS = self.config["NUM_JOINTS"]
        self.CAMERA_WIDTH = self.config["CAMERA_WIDTH"]
        self.CAMERA_HEIGHT = self.config["CAMERA_HEIGHT"]
        self.CAMERA_INDICES = self.config["CAMERA_INDICES"]
        self.STREAM_FREQ = float(self.config.get("STREAM_FREQ", 10))
        if self.STREAM_FREQ <= 0:
            raise ValueError("STREAM_FREQ must be positive")
        # self.SERIAL_PORT = self.config["SERIAL_PORT"]

        self.BTN_L_WHITE = self.config["BTN_L_WHITE"]
        self.BTN_L_BLUE = self.config["BTN_L_BLUE"]
        self.BTN_R_BLUE = self.config.get("BTN_R_BLUE", self.BTN_L_BLUE + 4)
        if not 0 <= self.BTN_L_BLUE < 8 or not 0 <= self.BTN_R_BLUE < 8:
            raise ValueError("blue-button indices must be within the 8-element button array")

        self.HOME_LEFT = self.config.get("HOME_LEFT", [0.0] * 7)
        self.HOME_RIGHT = self.config.get("HOME_RIGHT", [0.0] * 7)
        self.ROBOT_TYPE = self.config.get("ROBOT_TYPE", self.config["robot"]["type"])
        self.episode_cycle_enabled = bool(self.config.get("episode_cycle", {}).get("enabled", False))
        if self.episode_cycle_enabled and self.ROBOT_TYPE != "d3_right":
            raise ValueError("episode_cycle currently supports only the D3 right arm")
        exo_cfg = self.config.get("exo", {})
        self.exo_stale_timeout_s = float(exo_cfg.get("stale_timeout_s", 0.75))
        self.exo_frame_max_age_s = float(exo_cfg.get("frame_max_age_s", 0.25))
        self.exo_reconnect_interval_s = float(exo_cfg.get("reconnect_interval_s", 2.0))
        if not all(np.isfinite(value) and value > 0 for value in (
            self.exo_stale_timeout_s,
            self.exo_frame_max_age_s,
            self.exo_reconnect_interval_s,
        )) or self.exo_frame_max_age_s > self.exo_stale_timeout_s:
            raise ValueError("invalid exoskeleton freshness/reconnect intervals")

        # ========== 业务状态变量 ==========
        self.state = self.State.IDLE
        self.prev_teleop_btn = False
        self.prev_record_btn = False
        self.prev_white_btn = False

        self.episode_idx = 0
        self.frame_count = 0
        self.skipped_camera_frames = 0
        self.t0 = 0.0
        self.add_frame_times = deque(maxlen=300)
        self.last_report = 0.0

        # 硬件句柄
        self.exo = None
        self.robot_ctrl = None
        # self.robot_reader = None
        self.camera_broker: CameraBroker | None = None
        self.camera_shapes: dict[str, tuple[int, int]] = {}
        self.camera_feature_names: dict[str, str] = {}
        self.camera_required_unavailable = False
        self.has_video = False
        self.dataset = None

        # The dashboard is a best-effort observer.  It owns no actuator and
        # never sends a D3 command, even when a browser is open.
        self.dashboard_cfg = dict(self.config.get("dashboard", {}))
        self._telemetry: TelemetryPublisher | None = None
        self._last_telemetry_tick = 0.0
        self._last_preview_sequence: dict[str, int] = {}
        self.events: deque[dict[str, str]] = deque(maxlen=20)

        # ========== 录制线程相关 ==========
        self._recorder_thread = None
        self._thread_running = False        # 线程总运行开关
        self._is_recording = False          # 录制使能（主线程控制）
        self._recording_lock = threading.Lock()
        self._record_last_tick = 0.0

        # 外骨骼数据缓存 + 线程锁（解决串口多线程争抢问题）
        self._exo_lock = threading.Lock()
        self._latest_exo_data = None
        self._last_exo_seen_monotonic = time.perf_counter()
        self._next_exo_reconnect_monotonic = 0.0
        self._exo_reconnect_pending = False

    def _event(self, message: str) -> None:
        """Record a concise operator-visible event without changing control flow."""
        self.events.appendleft({"time": datetime.now().strftime("%H:%M:%S"), "message": message})

    def _camera_specs(self) -> list[CameraSpec]:
        """Accept legacy integer indices and stable `/dev/v4l/by-id` paths."""
        configured = self.config.get("cameras")
        specs: list[CameraSpec] = []
        if configured:
            for entry in configured:
                device = entry["device"]
                name = str(entry.get("name", f"camera_{device}"))
                specs.append(
                    CameraSpec(
                        name=name,
                        device=device,
                        width=int(entry.get("width", self.CAMERA_WIDTH)),
                        height=int(entry.get("height", self.CAMERA_HEIGHT)),
                        fps=float(entry.get("fps", 30)),
                    )
                )
        else:
            specs = [
                CameraSpec(
                    name=f"camera_{idx}",
                    device=int(idx),
                    width=self.CAMERA_WIDTH,
                    height=self.CAMERA_HEIGHT,
                )
                for idx in self.CAMERA_INDICES
            ]
        names = [spec.name for spec in specs]
        if len(names) != len(set(names)):
            raise ValueError("camera names must be unique")
        return specs

    def _load_config(self, config_path: str) -> dict:
        cfg_file = Path(config_path)
        if not cfg_file.exists():
            raise FileNotFoundError(f"配置文件不存在: {cfg_file.resolve()}")
        with open(cfg_file, "r", encoding="utf-8") as f:
            config = yaml.safe_load(f)
        print(f"✅ 加载配置：{cfg_file.resolve()}")
        return config

    def _init_cameras(self) -> dict[str, tuple[int, int]]:
        specs = self._camera_specs()
        if not specs:
            print("[摄像头] 未配置；Dashboard 将显示无画面状态")
            return {}
        self.camera_broker = CameraBroker(
            specs,
            preview_fps=float(self.dashboard_cfg.get("preview_fps", 15)),
        )
        shapes = self.camera_broker.start()
        for spec in specs:
            shape = shapes.get(spec.name)
            if shape is None:
                print(f"[摄像头] {spec.name} ({spec.device}) 打开失败，录制时将拒绝缺帧")
                self._event(f"摄像头 {spec.name} 打开失败")
                continue
            w, h = shape
            print(f"[摄像头] {spec.name} 就绪 {w}×{h}")
        return shapes

    def _build_features(self) -> dict:
        features = {}
        # 遍历配置里所有特征定义
        for feat_key, spec in self.feature_specs.items():
            ref_key = spec["ref_name_list"]
            name_array = self.name_library[ref_key]
            features[feat_key] = {
                "dtype": spec["dtype"],
                "shape": (len(name_array),),
                "names": name_array
            }
        # 自动追加相机video特征
        for feature_name, (w, h) in self.camera_shapes.items():
            features[feature_name] = {
                "dtype": "video",
                "shape": (h, w, 3),
                "names": ["height", "width", "channel"]
            }
        return features

    def init_hardware(self):
        print("\n[硬件初始化]")
        try:
            self.exo = ExoReader(exo_cfg = self.config["exo"])
            self.exo.open()
            time.sleep(0.5)
            # self.robot_ctrl = RobotController()
            robot_cfg = dict(self.config["robot"])
            # Cartesian D3 retargeting needs the official exoskeleton geometry,
            # while legacy controllers continue to receive the same robot-only
            # configuration they used before.
            if robot_cfg.get("type") == "d3_right":
                robot_cfg["exo_kinematics"] = dict(
                    self.config.get("exo", {}).get("kinematics", {})
                )
            self.robot_ctrl = create_robot_controller(robot_cfg)
            self.robot_ctrl.open(10)
            if not self.robot_ctrl.requires_home:
                self.state = self.State.HOME
            # self.robot_reader = RobotReader()
            camera_shapes = self._init_cameras()
            self.camera_shapes = {
                f"observation.images.{name}": shape for name, shape in camera_shapes.items()
            }
            self.camera_feature_names = {
                f"observation.images.{name}": name for name in camera_shapes
            }
            self.has_video = len(self.camera_shapes) > 0
            self.camera_required_unavailable = bool(
                self.camera_broker
                and len(camera_shapes) != len(self.camera_broker.configured_names)
            )
            print("[硬件初始化] 完成\n")
        except Exception:
            # Startup pose and workspace validation happen while opening the
            # controller.  Do not leave an armed D3 or an open serial/camera
            # handle behind if any initialization step rejects the session.
            self.release_hardware()
            raise

    def init_dashboard(self) -> None:
        # Existing collection configurations keep their prior behaviour unless
        # they explicitly opt in to the local dashboard.
        if not self.dashboard_cfg.get("enabled", False):
            return
        endpoint = str(self.dashboard_cfg.get("telemetry_endpoint", "tcp://127.0.0.1:8766"))
        try:
            self._telemetry = TelemetryPublisher(endpoint)
            print(f"[Dashboard] 遥测发布已启动：{endpoint}")
            self._event("Dashboard 遥测发布已启动")
        except Exception as exc:
            # Dashboard failures cannot prevent a safe collector startup.
            print(f"[Dashboard] 未启动：{exc}")
            self._event(f"Dashboard 未启动：{exc}")

    def release_hardware(self):
        print("\n[释放硬件资源]")
        try:
            if self.exo:
                self.exo.close()
            if self.robot_ctrl:
                self.robot_ctrl.close()
            # if self.robot_reader:
            #     self.robot_reader.close()
            if self.camera_broker:
                self.camera_broker.close()
                self.camera_broker = None
            if self._telemetry:
                self._telemetry.close()
                self._telemetry = None
            print("硬件全部关闭")
        except Exception as e:
            print(f"释放异常: {e}")

    def validate_frame_data(self, frame_data: dict):
        for feat_key, spec in self.feature_specs.items():
            ref_key = spec["ref_name_list"]
            expect_len = len(self.name_library[ref_key])
            arr = frame_data[feat_key]
            if len(arr) != expect_len:
                raise ValueError(
                    f"【维度不匹配】{feat_key} 期望长度:{expect_len}, 实际:{len(arr)}"
                )

    # ===================== 录制线程主循环 =====================
    def _recorder_loop(self):
        print("[录制子线程] 启动成功")
        sample_dt = 1.0 / self.FPS
        self._record_last_tick = time.perf_counter()
        while self._thread_running:
            now = time.perf_counter()
            if self._is_recording:
                next_tick = self._record_last_tick + sample_dt
                if now >= next_tick:
                    try:
                        if (
                            self.exo is not None
                            and hasattr(self.exo, "telemetry_age_s")
                            and self.exo.telemetry_age_s() > self.exo_frame_max_age_s
                        ):
                            self._record_last_tick = next_tick
                            continue
                        robot_joints = self.robot_ctrl.get_joint_state()
                        if len(robot_joints) != self.NUM_JOINTS:
                            raise ValueError(
                                f"【get_joint_state 维度不匹配】期望长度:{self.NUM_JOINTS}, 实际:{len(robot_joints)}"
                            )
                        with self._exo_lock:
                            exo_data = self._latest_exo_data
                        if exo_data is not None:
                            frame_data = {
                                "observation.state": robot_joints,
                                "action": self.robot_ctrl.action_for_dataset(exo_data["action"]),
                                "observation.joystick": exo_data["joystick"],
                                "observation.button": exo_data["button"],
                                "task": "teleop",
                            }
                            missing_camera = False
                            if self.camera_broker:
                                for feature_name, camera_name in self.camera_feature_names.items():
                                    frame = self.camera_broker.get_rgb(camera_name)
                                    if frame is None:
                                        missing_camera = True
                                        break
                                    frame_data[feature_name] = frame
                            if missing_camera:
                                self.skipped_camera_frames += 1
                                self._record_last_tick = next_tick
                                continue
                            try:
                                self.validate_frame_data(frame_data)
                            except ValueError as err:
                                print(f"[帧数据校验失败] {err}")
                                continue
                            t_add = time.perf_counter()
                            with self._recording_lock:
                                # A blue/red stop can arrive while cameras are
                                # being read. Never append after save_episode.
                                if self._is_recording:
                                    self.dataset.add_frame(frame_data)
                                    cost_ms = (time.perf_counter() - t_add) * 1000
                                    self.add_frame_times.append(cost_ms)
                                    self.frame_count += 1
                        # 关键：使用理论时刻推进，不用当前now
                        self._record_last_tick = next_tick
                    except Exception as e:
                        print(f"[录制线程异常] {e}")
            # 短休眠降低CPU占用
            time.sleep(0.0005)

    def _robot_telemetry(self) -> dict:
        if self.robot_ctrl is None:
            return {"connection": "uninitialized"}
        snapshot = getattr(self.robot_ctrl, "telemetry_snapshot", None)
        if callable(snapshot):
            try:
                return dict(snapshot())
            except Exception as exc:
                return {"connection": "error", "error": str(exc)}
        return {"connection": "unsupported"}

    def _publish_dashboard(self, exo_data: dict | None, now: float, force: bool = False) -> None:
        if self._telemetry is None:
            return
        status_hz = max(float(self.dashboard_cfg.get("status_hz", 10)), 1.0)
        if not force and now - self._last_telemetry_tick < 1.0 / status_hz:
            return
        self._last_telemetry_tick = now
        elapsed = now - self.t0 if self.state == self.State.RECORDING and self.t0 else 0.0
        output_path = str(self.dataset.root) if self.dataset is not None else None
        try:
            # OUTPUT_ROOT is a prefix and normally does not exist until the
            # first dataset is created, so measure its nearest existing parent.
            disk_path = Path(self.OUTPUT_ROOT)
            while not disk_path.exists() and disk_path.parent != disk_path:
                disk_path = disk_path.parent
            free_disk_gb = shutil.disk_usage(disk_path).free / 1024**3
        except OSError:
            free_disk_gb = None
        right_action = []
        right_raw = []
        if exo_data is not None:
            action = exo_data.get("action")
            if action is not None and len(action) >= 14:
                right_action = np.asarray(action[7:14], dtype=np.float64).tolist()
            raw_right = exo_data.get("raw_right_joint_rad")
            if raw_right is not None and len(raw_right) == 7:
                right_raw = np.asarray(raw_right, dtype=np.float64).tolist()
        cameras = self.camera_broker.status() if self.camera_broker else {}
        payload = {
            "collection": {
                "state": self.state,
                "episode_index": self.episode_idx,
                "frame_count": self.frame_count,
                "skipped_camera_frames": self.skipped_camera_frames,
                "elapsed_s": elapsed,
                "actual_fps": self.frame_count / elapsed if elapsed > 0 else None,
                "target_fps": self.FPS,
                "add_frame_p95_ms": (
                    float(np.percentile(self.add_frame_times, 95)) if self.add_frame_times else None
                ),
                "dataset_root": output_path,
                "free_disk_gb": free_disk_gb,
            },
            "exoskeleton": {
                "connected": exo_data is not None,
                "telemetry_age_s": (
                    self.exo.telemetry_age_s()
                    if self.exo is not None and hasattr(self.exo, "telemetry_age_s")
                    else None
                ),
                "right_action_rad": right_action,
                "right_joint_raw_rad": right_raw,
                "red_button": bool(exo_data.get("red_button")) if exo_data else False,
                # Raw calibration signals only.  Quaternion ordering and the
                # physical location of the optional extra IMU must be
                # identified before either signal can enter a control path.
                "source_timestamp_s": (
                    float(exo_data["source_timestamp_s"])
                    if exo_data and exo_data.get("source_timestamp_s") is not None
                    else None
                ),
                "telemetry_format_version": (
                    int(exo_data.get("telemetry_format_version", 1))
                    if exo_data
                    else None
                ),
                "torso_quat_raw": (
                    np.asarray(exo_data.get("torso_quat_raw", []), dtype=np.float64).tolist()
                    if exo_data
                    else []
                ),
                "extra_quat_raw": (
                    np.asarray(exo_data.get("extra_quat_raw", []), dtype=np.float64).tolist()
                    if exo_data
                    else []
                ),
            },
            "robot": self._robot_telemetry(),
            "cameras": cameras,
            "events": list(self.events),
        }
        self._telemetry.publish_status(payload)
        if self.camera_broker:
            for camera_name in self.camera_broker.configured_names:
                preview = self.camera_broker.get_preview(camera_name)
                if preview is None:
                    continue
                jpeg, metadata = preview
                if self._last_preview_sequence.get(camera_name) == metadata["sequence"]:
                    continue
                self._last_preview_sequence[camera_name] = metadata["sequence"]
                self._telemetry.publish_frame(camera_name, jpeg, metadata)

    def start_recorder_thread(self):
        """启动录制线程"""
        self._thread_running = True
        self._recorder_thread = threading.Thread(target=self._recorder_loop, daemon=True)
        self._recorder_thread.start()

    def stop_recorder_thread(self):
        """停止录制线程，等待回收"""
        self._thread_running = False
        if self._recorder_thread and self._recorder_thread.is_alive():
            self._recorder_thread.join()

    def _print_banner(self):
        print(f"\n{'='*60}")
        print(f"  外骨骼遥操作 + 子线程异步录制")
        print(f"{'='*60}")
        if self.episode_cycle_enabled:
            print("🔵蓝键：从 P3 开始录制/结束保存并回 P3；🔴红键：中止跟随（不自动回位）")
        else:
            print(f"⚪白色按键：归位 | 🔴红色按键：遥操作开关 | 🔵蓝色按键：录制开关")
        print(f"Ctrl+C 安全退出程序\n")

    def _capture_teleop_reference(self, exo_data: dict) -> None:
        action = exo_data["action"]
        left_target = action[:7].tolist()
        right_target = action[7:].tolist()
        if getattr(self.robot_ctrl, "uses_raw_right_exoskeleton", False):
            right_target = np.asarray(exo_data["raw_right_joint_rad"], dtype=np.float64).tolist()
        self.robot_ctrl.align_for_teleop(left_target, right_target, duration=2.0, frequency=100)
        self.robot_ctrl.capture_gripper_reference(exo_data["joystick"])

    def _save_current_episode(self, now: float) -> None:
        with self._recording_lock:
            self._is_recording = False
            if self.frame_count > 0:
                self.dataset.save_episode()
                elapsed = now - self.t0
                fps_real = self.frame_count / elapsed if elapsed > 0 else 0.0
                print(f"\n[■] Episode {self.episode_idx} 保存 | 帧数:{self.frame_count} 实际fps:{fps_real:.1f}")
                self._event(f"保存 Episode {self.episode_idx}：{self.frame_count} 帧")
                self.episode_idx += 1
            else:
                print("[■] 本段没有有效帧；未创建空 Episode")
                self._event("本段没有有效帧，未保存空 Episode")
            self.frame_count = 0

    def _return_after_episode(self) -> None:
        self.state = self.State.RETURNING
        self._event("正在安全回到 P3_ready；遥操和录制已关闭")
        self._publish_dashboard(None, time.perf_counter(), force=True)
        print("[D3] 保存完成，检查回 P3_ready 的完整路径并低速回位")
        try:
            self.robot_ctrl.return_to_collection_ready()
        except Exception as exc:
            self.state = self.State.IDLE
            self._event(f"自动回位失败，已锁定下一段：{exc}")
            print(f"[D3] 自动回位失败，禁止下一段录制：{exc}")
            self._publish_dashboard(None, time.perf_counter(), force=True)
            return
        self.state = self.State.HOME
        self._event("已回到 P3_ready；等待蓝键开始下一段")
        print("[D3] 已回到 P3_ready；等待蓝键开始下一段")
        self._publish_dashboard(None, time.perf_counter(), force=True)
        # Discard button edges pressed during the blocking return motion.
        self.exo.read()

    def _attempt_exo_reconnect(self, now: float) -> None:
        """Reconnect only while HOME, where no teleop motion is authorized."""
        self._next_exo_reconnect_monotonic = now + self.exo_reconnect_interval_s
        print("[外骨骼] 遥测超时，尝试重新连接 USB 串口")
        self._event("外骨骼遥测超时，正在重新连接 USB")
        try:
            self.exo.close()
            candidate = ExoReader(exo_cfg=self.config["exo"])
            candidate.open()
        except Exception as exc:
            print(f"[外骨骼] 重连失败：{exc}")
            self._event(f"外骨骼重连失败：{exc}")
            return
        self.exo = candidate
        self._exo_reconnect_pending = True
        print("[外骨骼] 串口已重新打开，等待新遥测")

    def _handle_missing_exo(self, now: float) -> None:
        with self._exo_lock:
            self._latest_exo_data = None
        if now - self._last_exo_seen_monotonic >= self.exo_stale_timeout_s:
            if self.state in (self.State.TELEOP, self.State.RECORDING):
                self.robot_ctrl.stop_motion("exoskeleton_telemetry_lost")
                if self.state == self.State.RECORDING:
                    self._save_current_episode(now)
                self.state = self.State.IDLE
                self._event("外骨骼 USB 遥测中断；已停机并锁定下一段")
                print("[外骨骼] 遥测中断；已停止遥操，检查 USB 后重启程序")
                self._publish_dashboard(None, now, force=True)
            elif (
                self.episode_cycle_enabled
                and self.state == self.State.HOME
                and now >= self._next_exo_reconnect_monotonic
            ):
                self._attempt_exo_reconnect(now)
        self._publish_dashboard(None, now)

    def joystick_to_vel(self, raw_x: int, raw_y: int, dead_zone: int = 60):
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

    def run(self):
        self.init_hardware()
        self.init_dashboard()
        self.start_recorder_thread()
        self._print_banner()
        features = self._build_features()
        self._publish_dashboard(None, time.perf_counter(), force=True)
        stream_period_s = 1.0 / self.STREAM_FREQ
        next_stream_deadline = time.perf_counter()

        try:
            while True:
                exo_data = self.exo.read()

                self.robot_ctrl.tick()
                if exo_data is None:
                    self._handle_missing_exo(time.perf_counter())
                    time.sleep(0.01)
                    continue
                now = time.perf_counter()
                self._last_exo_seen_monotonic = now
                if self._exo_reconnect_pending:
                    self._exo_reconnect_pending = False
                    self._event("外骨骼 USB 已恢复；等待蓝键开始下一段")
                    print("[外骨骼] 新遥测已到达，蓝键可继续使用")

                # 更新全局外骨骼缓存（线程安全）
                with self._exo_lock:
                    self._latest_exo_data = exo_data

                button_events = exo_data.get("button_press_event")
                if button_events is None:
                    # Backward-compatible fallback for an older ExoReader.
                    teleop_btn = bool(exo_data["red_button"])
                    record_btn = bool(
                        exo_data["button"][self.BTN_L_BLUE]
                        or exo_data["button"][self.BTN_R_BLUE]
                    )
                    white_btn = bool(exo_data["button"][self.BTN_L_WHITE])
                else:
                    # Button press edges are latched at exoskeleton telemetry
                    # rate, then consumed here exactly once.
                    teleop_btn = bool(exo_data.get("red_button_event", False))
                    record_btn = bool(
                        button_events[self.BTN_L_BLUE]
                        or button_events[self.BTN_R_BLUE]
                    )
                    white_btn = bool(button_events[self.BTN_L_WHITE])


                # ========== 白色按钮：归位 ==========
                if white_btn and not self.prev_white_btn:
                    if not self.robot_ctrl.requires_home:
                        print("[⚪] D3 右臂模式不执行自动归位")
                        self._event("白键：D3 模式不执行自动归位")
                    elif self.state in (self.State.IDLE, self.State.HOME):
                        was_idle = (self.state == self.State.IDLE)
                        print(f"\n[⚪] 执行归位")
                        try:
                            self.robot_ctrl.set_joint_target(self.HOME_LEFT, self.HOME_RIGHT, duration=2.0, frequency=100)
                            if was_idle:
                                self.state = self.State.HOME
                                print("[⚪] 归位完成 → HOME状态")
                                self._event("归位完成")
                        except Exception as e:
                            print(f"归位失败：{e}")
                    else:
                        print("[⚪] ⚠ 请先退出遥操作再归位")
                self.prev_white_btn = white_btn

                # ========== 红色按钮：遥操作开关 ==========
                if teleop_btn and not self.prev_teleop_btn:
                    if self.state == self.State.IDLE:
                        print("[🔴] ⚠ 先归位！")
                    elif self.state == self.State.HOME:
                        if self.episode_cycle_enabled:
                            print("[🔴] 循环采集模式请用蓝键开始；红键不接管机械臂")
                        else:
                            if self.robot_ctrl.alignment_moves_robot:
                                print("[🔴] 平滑对齐初始姿态...")
                            else:
                                print("[🔴] 捕获外骨骼/机器人参考姿态...")
                            self._capture_teleop_reference(exo_data)
                            if self.robot_ctrl.alignment_moves_robot:
                                time.sleep(3)
                            self.state = self.State.TELEOP
                            print("[🔴] 进入遥操作")
                            self._event("进入遥操作")
                    elif self.state == self.State.TELEOP:
                        self.robot_ctrl.stop_motion("red_button_teleop_exit")
                        self.state = (
                            self.State.HOME
                            if not self.robot_ctrl.requires_home
                            else self.State.IDLE
                        )
                        print("[🔴] 退出遥操作")
                        self._event("退出遥操作")
                    elif self.state == self.State.RECORDING:
                        # 停止录制
                        self.robot_ctrl.stop_motion("red_button_recording_exit")
                        self._save_current_episode(now)
                        self.state = (
                            self.State.HOME
                            if not self.robot_ctrl.requires_home and not self.episode_cycle_enabled
                            else self.State.IDLE
                        )
                        print("[🔴] 停止录制，退出遥操作")
                        self._event("红键停止录制；未自动回位" if self.episode_cycle_enabled else "停止录制并退出遥操作")
                self.prev_teleop_btn = teleop_btn

                # ========== 蓝色按钮：录制启停 ==========
                if record_btn and not self.prev_record_btn:
                    if self.state == self.State.TELEOP or (
                        self.episode_cycle_enabled and self.state == self.State.HOME
                    ):
                        # 开启录制
                        cameras_unhealthy = bool(
                            self.camera_broker
                            and any(
                                not camera["healthy"]
                                for camera in self.camera_broker.status().values()
                            )
                        )
                        if self.camera_required_unavailable or cameras_unhealthy:
                            print("[🔵] 摄像头未就绪，拒绝开始会产生缺失图像的 Episode")
                            self._event("拒绝开始录制：至少一路配置摄像头未就绪")
                            self.prev_record_btn = record_btn
                            self._publish_dashboard(exo_data, now, force=True)
                            continue
                        if self.episode_cycle_enabled:
                            if not self.robot_ctrl.is_at_collection_ready():
                                print("[🔵] 右臂不在 P3_ready，拒绝开始 Episode")
                                self._event("拒绝开始：右臂不在 P3_ready")
                                self.prev_record_btn = record_btn
                                continue
                            # Each episode starts with a fresh exoskeleton and
                            # gripper reference; the prior mapping is discarded.
                            self._capture_teleop_reference(exo_data)
                        if self.dataset is None:
                            stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
                            out_path = Path(f"{self.OUTPUT_ROOT}_{stamp}")
                            self.dataset = LeRobotDataset.create(
                                repo_id=self.DATASET_NAME,
                                fps=self.FPS,
                                features=features,
                                root=str(out_path),
                                robot_type=self.ROBOT_TYPE,
                                use_videos=self.has_video,
                                image_writer_processes=4,
                                image_writer_threads=4,
                                streaming_encoding=self.has_video,
                            )
                            print(f"\n数据集创建路径：{out_path}")
                        self.state = self.State.RECORDING
                        with self._recording_lock:
                            self._record_last_tick = time.perf_counter()
                            self.frame_count = 0
                            self.skipped_camera_frames = 0
                            self.add_frame_times.clear()
                            self.t0 = now
                            self._is_recording = True
                        print(f"[🔵] 开始录制 Episode {self.episode_idx}")
                        self._event(f"开始录制 Episode {self.episode_idx}")

                    elif self.state == self.State.RECORDING:
                        if self.episode_cycle_enabled:
                            try:
                                self.robot_ctrl.assert_return_release_ready()
                            except SafetyViolation as exc:
                                print(f"[🔵] 结束录制前请松开夹爪并等待张开：{exc}")
                                self._event(f"暂缓结束录制：{exc}")
                                self.prev_record_btn = record_btn if button_events is None else False
                                self._publish_dashboard(exo_data, now, force=True)
                                continue
                            self.robot_ctrl.stop_motion("blue_button_episode_end")
                        self._save_current_episode(now)
                        if self.episode_cycle_enabled:
                            self._return_after_episode()
                        else:
                            self.state = self.State.TELEOP
                            print("[🔵] 停止录制，保持遥操作")
                # Latched events are already one-shot press edges. Requiring
                # an intervening empty read can drop the next episode's press
                # immediately after a blocking return-to-ready operation.
                self.prev_record_btn = record_btn if button_events is None else False

                # ========== 遥操作运动下发 ==========
                # In cycle mode the first accepted dataset frame must show
                # the measured P3 start pose, before any teleop/gripper target.
                first_frame_pending = (
                    self.episode_cycle_enabled
                    and self.state == self.State.RECORDING
                    and self.frame_count == 0
                )
                if self.state in (self.State.TELEOP, self.State.RECORDING) and not first_frame_pending:
                    action = exo_data["action"]
                    left_target = action[:7].tolist()
                    right_target = action[7:].tolist()
                    if getattr(self.robot_ctrl, "uses_raw_right_exoskeleton", False):
                        right_target = np.asarray(
                            exo_data["raw_right_joint_rad"], dtype=np.float64
                        ).tolist()
                    self.robot_ctrl.set_joint_target(left_target, right_target, duration=2.0, frequency=100)
                    self.robot_ctrl.set_gripper_input(exo_data["joystick"])

                # ========== 性能打印 ==========
                if self.state == self.State.RECORDING and now - self.last_report >= 5 and self.add_frame_times:
                    avg_t = sum(self.add_frame_times) / len(self.add_frame_times)
                    print(f"[性能] add_frame平均耗时 {avg_t:.2f}ms")
                    self.add_frame_times.clear()
                    self.last_report = now

                if self.state in (self.State.TELEOP, self.State.RECORDING):
                    joystick = exo_data["joystick"]
                    v,w = self.joystick_to_vel(joystick[0], joystick[1])
                    self.robot_ctrl.set_speed(v, w)
                self._publish_dashboard(exo_data, now)

                # Keep an absolute deadline.  Sleeping for one full period
                # after doing FK, safety checks, logging and dashboard work
                # made a configured 30 Hz loop run at only ~24 Hz.  Absolute
                # scheduling accounts for work already performed and skips
                # missed deadlines instead of accumulating additional lag.
                next_stream_deadline += stream_period_s
                sleep_s = next_stream_deadline - time.perf_counter()
                if sleep_s > 0.0:
                    time.sleep(sleep_s)
                else:
                    missed = int((-sleep_s) // stream_period_s) + 1
                    next_stream_deadline += missed * stream_period_s

        except KeyboardInterrupt:
            print("\n\n[用户中断，准备退出]")
            self._event("用户中断，正在安全退出")
            # 关闭录制
            if self.state == self.State.RECORDING:
                self.robot_ctrl.stop_motion("keyboard_interrupt")
                self._save_current_episode(time.perf_counter())
            else:
                with self._recording_lock:
                    self._is_recording = False
            if self.dataset is not None:
                print("finalize数据集...")
                self.dataset.finalize()
        finally:
            self.stop_recorder_thread()
            self.release_hardware()
            if self.dataset:
                print(f"\n数据集根目录：{self.dataset.root}")
                print(f"总episode数量：{self.dataset.num_episodes}")
            print("程序正常退出")


if __name__ == "__main__":
    def _save_and_exit_on_term(_signum, _frame):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, _save_and_exit_on_term)
    parser = argparse.ArgumentParser(description="外骨骼遥操作与 LeRobot 数据录制")
    parser.add_argument("--config", default="config/config.yaml")
    args = parser.parse_args()
    recorder = ExoTeleopRecorder(args.config)
    recorder.run()
