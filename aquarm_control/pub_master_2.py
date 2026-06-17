#!/usr/bin/env python3
#python3.10 pub_master_2.py --interface 192.168.2.25 --peer 192.168.2.100
#python3 sub_master.py --interface 192.168.2.100 --peer 192.168.2.25

from __future__ import annotations

import argparse
import csv
import ctypes
import html
import importlib.util
import math
import os
import signal
import sys
import time
import traceback
from dataclasses import dataclass, field
from pathlib import Path
from threading import Event, Lock


ROOT = Path(__file__).resolve().parent
SDK_ROOT = (ROOT / "kcan_sdk-develop-6.1.1").resolve()
SDK_PYTHON = SDK_ROOT / "python"
SDK_LIB = SDK_ROOT / "lib" / "libkalman_kcan.so"
KCAN_TPDO1_BASE = 0x180
POSITION_PI_RAD = math.pi
POSITION_TWO_PI_RAD = math.tau
GRIPPER_NODE_ID = 7
GRIPPER_ENCODER_CLOSED_RAD = 0.0
GRIPPER_ENCODER_OPEN_RAD = math.pi / 2.0
GRIPPER_COMMAND_CLOSED_RAD = 0.0
GRIPPER_COMMAND_OPEN_RAD = -22.0
GRIPPER_ENCODER_DEADZONE_MIN = -2.0
ARM_CUSTOM_BUTTON_INDEX = 12
ARM_CUSTOM2_BUTTON_INDEX = 13
ARM_ENABLE_BUTTON_INDEX = 14
ARM_CONTROL_BUTTON_INDEX = 15
ARM_PRESET_BUTTON_INDEX = 16
ARM_WORK_BUTTON_INDEX = 17
ARM_ENCODER_MISSING_BUTTON_INDEX = 21
ARM_POSITION_MODE = 3

# RIGHT = [0.0, -0, -0.15, 0.2, 0.1, 0.8, 0.0]
# LEFT = [0.0, 0, 0.2, 0.0, 0.05, 0.0, 0.0]
# OLD CUSTOM2_MODE_RIGHT = [0.0, 0.0, -3.14, 0.3, 3.14, 0.00, 0.0]
# OLD CUSTOM2_MODE_LEFT = [0.0, 0.0, 3.14, 0.0, -3.14, 0.0, 0.0]
CUSTOM2_MODE_RIGHT = [0.0, 0.0, -3.29, 0.3, 3.24, 0.8, 0.0]
CUSTOM2_MODE_LEFT = [0.0, 0.0, 3.34, 0.0, -3.09, 0.0, 0.0]

# OLD CUSTOM_MODE_RIGHT = [2.10, 0.0, -3.14, 0.0, 3.14, 0.0, 0.0]
# OLD CUSTOM_MODE_LEFT = [-2.10, 0.0, 3.14, 0.0, -3.14, 0.0, 0.0]
CUSTOM_MODE_RIGHT = [2.10, 0.0, -3.29, 0.3, 3.24, 0.8, 0.0]
CUSTOM_MODE_LEFT = [-2.10, 0.0, 3.34, 0.0, -3.09, 0.0, 0.0]

DRIVE_MODE_RIGHT = [4.71, -1.52, -3.00, -0.3, 3.14, 0.0, 0.0]
DRIVE_MODE_LEFT = [-4.71, 1.62, 2.7, 0.0, -3.14, 0.0, 0.0]

# OLD ENCODER_MISSING_RIGHT = [0.0, -1.57, 0.0, 0.0, 0.0, 0.0, 0.0]
# OLD ENCODER_MISSING_LEFT = [0.0, 1.57, 0.0, 0.0, 0.0, 0.0, 0.0]
ENCODER_MISSING_RIGHT = [0.0, -1.57, -0.15, 0.3, 0.1, 0.8, 0.0]
ENCODER_MISSING_LEFT = [0.0, 1.57, 0.2, 0.0, 0.05, 0.0, 0.0]
INITIAL_MODE_RIGHT = list(ENCODER_MISSING_RIGHT)
INITIAL_MODE_LEFT = list(ENCODER_MISSING_LEFT)
# OLD WORK_MODE_RIGHT = [2.10, -1.57, -0.0, -0.0, 0.0, 0.0, 0.0]
# OLD WORK_MODE_LEFT = [-2.10, 1.57, 0.0, 0.0, 0.0, 0.0, 0.0]
WORK_MODE_RIGHT = [2.10, -1.57, -0.15, 0.3, 0.1, 0.8, 0.0]
WORK_MODE_LEFT = [-2.10, 1.57, 0.2, 0.0, 0.05, 0.0, 0.0]
DEFAULT_ARM_CSV_PATH = ROOT / "arm_motion_positions.csv"
MASTER_ARM_TRACK_ALPHA = float(os.environ.get("MASTER_ARM_TRACK_ALPHA", "0.2"))
MASTER_ARM_DEADBAND_RAD = float(os.environ.get("MASTER_ARM_DEADBAND_RAD", "0.01"))


def load_kcan_sdk():
    if not SDK_LIB.exists():
        raise RuntimeError(f"SDK library not found: {SDK_LIB}")
    if not SDK_PYTHON.exists():
        raise RuntimeError(f"SDK python module directory not found: {SDK_PYTHON}")

    ctypes.CDLL(str(SDK_LIB), mode=ctypes.RTLD_GLOBAL)

    modules = sorted(SDK_PYTHON.glob("kcan_sdk_py*.so"))
    if not modules:
        raise RuntimeError(f"SDK python module not found in: {SDK_PYTHON}")

    spec = importlib.util.spec_from_file_location("kcan_sdk_py", modules[0])
    if spec is None or spec.loader is None:
        raise RuntimeError(f"failed to load SDK python module: {modules[0]}")

    module = importlib.util.module_from_spec(spec)
    sys.modules["kcan_sdk_py"] = module
    spec.loader.exec_module(module)
    return module.KcanSDK


def load_qt():
    try:
        from PyQt5 import QtCore, QtWidgets

        return QtCore, QtWidgets
    except ImportError as exc:
        raise RuntimeError("PyQt5 is required. Install it with: python3 -m pip install PyQt5") from exc


KcanSDK = None
QtCore, QtWidgets = load_qt()


def apply_cyclonedds_options(interface: str | None, peers: list[str]) -> None:
    if not interface and not peers:
        return

    interface_xml = ""
    if interface:
        safe_interface = html.escape(interface, quote=True)
        interface_xml = (
            "<Interfaces>"
            f'<NetworkInterface address="{safe_interface}" priority="default" multicast="true" />'
            "</Interfaces>"
            "<AllowMulticast>true</AllowMulticast>"
        )

    peers_xml = ""
    if peers:
        peer_items = "".join(
            f'<Peer Address="{html.escape(peer, quote=True)}" />' for peer in peers
        )
        peers_xml = f"<Discovery><Peers>{peer_items}</Peers></Discovery>"

    os.environ["CYCLONEDDS_URI"] = (
        "<CycloneDDS>"
        "<Domain>"
        "<General>"
        f"{interface_xml}"
        "</General>"
        f"{peers_xml}"
        "</Domain>"
        "</CycloneDDS>"
    )


@dataclass(frozen=True)
class BoardConfig:
    name: str
    ip: str
    remote_port: int
    local_port: int


@dataclass
class JointValue:
    raw_position: float = 0.0
    position: float = 0.0
    updated: bool = False
    stamp: float = 0.0


@dataclass
class FirmwareEncoderProcessor:
    joint_count: int
    sensor_pos_inited: list[bool] = field(init=False)
    sensor_prev_position_rad: list[float] = field(init=False)
    sensor_turn_count: list[int] = field(init=False)

    def __post_init__(self) -> None:
        self.sensor_pos_inited = [False for _ in range(self.joint_count)]
        self.sensor_prev_position_rad = [0.0 for _ in range(self.joint_count)]
        self.sensor_turn_count = [0 for _ in range(self.joint_count)]

    def process(self, node_id: int, raw_position_rad: float) -> float:
        if node_id == GRIPPER_NODE_ID:
            return self._map_gripper_encoder_to_command(raw_position_rad)
        return self._unwrap_sensor_position(node_id - 1, raw_position_rad)

    def _unwrap_sensor_position(self, node_index: int, position_rad: float) -> float:
        if not 0 <= node_index < self.joint_count:
            return position_rad

        centered_position_rad = position_rad
        if centered_position_rad > POSITION_PI_RAD:
            centered_position_rad -= POSITION_TWO_PI_RAD

        if not self.sensor_pos_inited[node_index]:
            self.sensor_prev_position_rad[node_index] = centered_position_rad
            self.sensor_turn_count[node_index] = 0
            self.sensor_pos_inited[node_index] = True
        else:
            diff = centered_position_rad - self.sensor_prev_position_rad[node_index]
            if diff > POSITION_PI_RAD:
                self.sensor_turn_count[node_index] -= 1
            elif diff < -POSITION_PI_RAD:
                self.sensor_turn_count[node_index] += 1
            self.sensor_prev_position_rad[node_index] = centered_position_rad

        return (self.sensor_turn_count[node_index] * POSITION_TWO_PI_RAD) + centered_position_rad

    @staticmethod
    def _map_gripper_encoder_to_command(encoder_rad: float) -> float:
        closed = GRIPPER_ENCODER_CLOSED_RAD
        open_ = GRIPPER_ENCODER_OPEN_RAD
        span = open_ - closed
        low = min(closed, open_)
        high = max(closed, open_)
        clamped = min(max(encoder_rad, low), high)
        ratio = (clamped - closed) / span if span != 0.0 else 0.0
        ratio = min(max(ratio, 0.0), 1.0)
        command = GRIPPER_COMMAND_CLOSED_RAD + (
            (GRIPPER_COMMAND_OPEN_RAD - GRIPPER_COMMAND_CLOSED_RAD) * ratio
        )
        return 0.0 if command > GRIPPER_ENCODER_DEADZONE_MIN else command


@dataclass
class KcanSdkBoard:
    config: BoardConfig
    joint_count: int
    sdk: object = field(init=False)
    joints: list[JointValue] = field(init=False)
    processor: FirmwareEncoderProcessor = field(init=False)
    connected: bool = False
    sync_started: bool = False

    def __post_init__(self) -> None:
        self.joints = [JointValue() for _ in range(self.joint_count)]
        self.processor = FirmwareEncoderProcessor(self.joint_count)
        self.sdk = KcanSDK(self.joint_count)

    def connect(self, send_operational: bool, sync_period_sec: float | None) -> None:
        if not self.sdk.connect(
            self.config.ip,
            self.config.remote_port,
            self.config.local_port,
        ):
            raise RuntimeError(
                f"{self.config.name} connect failed: "
                f"{self.config.ip}:{self.config.remote_port} "
                f"local={self.config.local_port}"
            )
        self.connected = True

        if send_operational and not self.sdk.send_operational(0x00):
            raise RuntimeError(f"{self.config.name} send_operational failed")

        if sync_period_sec is not None:
            self.sdk.start_sync(sync_period_sec)
            self.sync_started = True

    def poll(self) -> None:
        now = time.monotonic()
        positions, _velocities, _torques = self.sdk.get_joint_arrays()

        for idx in range(self.joint_count):
            if not bool(self.sdk.is_joint_updated(idx)):
                continue

            raw_position = float(positions[idx]) if idx < len(positions) else 0.0
            node_id = idx + 1
            processed_position = self.processor.process(node_id, raw_position)
            self.joints[idx] = JointValue(
                raw_position=raw_position,
                position=processed_position,
                updated=True,
                stamp=now,
            )

    def snapshot(self) -> dict:
        rows = []
        for idx, joint in enumerate(self.joints, start=1):
            rows.append(
                {
                    "board": self.config.name,
                    "node": idx,
                    "can_id": KCAN_TPDO1_BASE + idx,
                    "raw_position": joint.raw_position,
                    "position": joint.position,
                    "updated": joint.updated,
                }
            )
        return {
            "name": self.config.name,
            "rows": rows,
        }

    def positions(self) -> list[float]:
        missing_defaults = (
            ENCODER_MISSING_LEFT
            if self.config.name == "Left"
            else ENCODER_MISSING_RIGHT
            if self.config.name == "Right"
            else []
        )
        return [
            joint.position
            if joint.updated
            else missing_defaults[idx]
            if idx < len(missing_defaults)
            else 0.0
            for idx, joint in enumerate(self.joints)
        ]

    def set_position_control_enabled(
        self,
        start_node: int,
        enabled: bool,
        mode: int,
        timeout_ms: int,
    ) -> tuple[bool, str]:
        failed: list[str] = []
        for node_id in range(start_node, start_node + self.joint_count):
            if enabled and not self.sdk.set_control_mode(node_id, mode, timeout_ms):
                failed.append(
                    f"{self.config.name}:{node_id}:mode(abort=0x{self.sdk.last_sdo_abort_code():08x})"
                )
                continue
            if not self.sdk.set_run(node_id, enabled, timeout_ms):
                failed.append(
                    f"{self.config.name}:{node_id}:run(abort=0x{self.sdk.last_sdo_abort_code():08x})"
                )
            time.sleep(0.002)

        if failed:
            return False, ", ".join(failed)
        return True, f"{self.config.name} {'enabled' if enabled else 'disabled'}"

    def send_position_command(self, targets: list[float], start_node: int) -> bool:
        values = [float(value) for value in targets[:self.joint_count]]
        try:
            return bool(self.sdk.send_joint_command(values, start_node))
        except TypeError:
            return bool(self.sdk.send_joint_command_with_start_node(values, start_node))

    def reset_encoders(
        self,
        start_node: int,
        reset_index: int,
        reset_sub: int,
        reset_flag: int,
        reset_type: str,
        timeout_ms: int,
    ) -> tuple[list[int], list[str]]:
        ok_nodes: list[int] = []
        failed: list[str] = []
        for node_id in range(start_node, start_node + self.joint_count):
            self.sdk.send_preoperational(node_id)
            if reset_type == "u8":
                ok = self.sdk.sdo_write_u8(
                    node_id,
                    reset_index,
                    reset_sub,
                    reset_flag & 0xFF,
                    timeout_ms,
                )
            elif reset_type == "u16":
                ok = self.sdk.sdo_write_u16(
                    node_id,
                    reset_index,
                    reset_sub,
                    reset_flag & 0xFFFF,
                    timeout_ms,
                )
            else:
                ok = self.sdk.sdo_write_u32(
                    node_id,
                    reset_index,
                    reset_sub,
                    reset_flag,
                    timeout_ms,
                )

            if ok:
                ok_nodes.append(node_id)
            else:
                failed.append(
                    f"{self.config.name}:{node_id}(abort=0x{self.sdk.last_sdo_abort_code():08x})"
                )
            time.sleep(0.002)
        return ok_nodes, failed

    def close(self) -> None:
        try:
            if self.sync_started:
                self.sdk.stop_sync()
        finally:
            if self.connected:
                self.sdk.disconnect()


BOARDS = (
    BoardConfig("Left", "169.254.200.10", 21000, 21001),
    BoardConfig("Right", "169.254.200.11", 22000, 22001),
)


class ArmJoyCommandController:
    def __init__(self, args: argparse.Namespace):
        self.args = args
        self.arm_enabled = False
        self.master_mode_enabled = False
        self.prev_enable_on = False
        self.prev_control_on = False
        self.prev_custom_on = False
        self.prev_custom2_on = False
        self.prev_preset_on = False
        self.prev_work_on = False
        self.prev_encoder_missing_on = False
        self.motion_start_t: float | None = None
        self.motion_duration = float(self.args.arm_move_duration)
        self.motion_start_left: list[float] = []
        self.motion_start_right: list[float] = []
        self.target_left: list[float] = []
        self.target_right: list[float] = []
        self.command_left: list[float] = []
        self.command_right: list[float] = []
        self.next_command_t = 0.0
        self._last_status = ""
        self.csv_rows = self.load_csv_rows(Path(self.args.arm_csv_path))
        self.csv_playback_active = False
        self.csv_index = 0

    def status(self) -> str:
        return self._last_status

    def handle_joy(self, joy_msg, boards: list[KcanSdkBoard]) -> str | None:
        buttons = list(getattr(joy_msg, "buttons", []) or [])
        enable_on = self._button_on(buttons, self.args.arm_enable_button)
        control_on = self._button_on(buttons, self.args.arm_control_button)
        custom_on = self._button_on(buttons, self.args.arm_custom_button)
        custom2_on = self._button_on(buttons, self.args.arm_custom2_button)
        preset_on = self._button_on(buttons, self.args.arm_preset_button)
        work_on = self._button_on(buttons, self.args.arm_work_button)
        encoder_missing_on = self._button_on(buttons, self.args.arm_encoder_missing_button)
        message = None

        if not enable_on:
            if self.arm_enabled:
                message = self.set_arm_enabled(False, boards)
            elif self.prev_enable_on:
                self.motion_start_t = None
                self.csv_playback_active = False
                self.master_mode_enabled = False
                self._last_status = (
                    f"arm enable disabled (button {self.args.arm_enable_button})"
                )
                message = self._last_status
        elif enable_on != self.prev_enable_on:
            message = self.set_arm_enabled(True, boards)

        if self.arm_enabled and control_on != self.prev_control_on:
            message = self.set_master_mode_enabled(control_on, boards)

        if enable_on and custom_on and not self.prev_custom_on:
            if self.start_motion(boards, CUSTOM_MODE_LEFT, CUSTOM_MODE_RIGHT):
                message = (
                    f"arm custom moving: button {self.args.arm_custom_button}, "
                    f"{self.args.arm_move_duration:.1f}s"
                )
            else:
                message = self._last_status

        if enable_on and custom2_on and not self.prev_custom2_on:
            if self.start_motion(boards, CUSTOM2_MODE_LEFT, CUSTOM2_MODE_RIGHT):
                message = (
                    f"arm custom2 moving: button {self.args.arm_custom2_button}, "
                    f"{self.args.arm_move_duration:.1f}s"
                )
            else:
                message = self._last_status

        if enable_on and preset_on and not self.prev_preset_on:
            if self.start_motion(boards, WORK_MODE_LEFT, WORK_MODE_RIGHT):
                message = (
                    f"arm preset moving: button {self.args.arm_preset_button}, "
                    f"{self.args.arm_move_duration:.1f}s"
                )
            else:
                message = self._last_status

        if enable_on and work_on and not self.prev_work_on:
            if self.start_csv_playback(boards):
                message = (
                    f"arm CSV playback started: button {self.args.arm_work_button}, "
                    f"{Path(self.args.arm_csv_path).name}"
                )
            else:
                message = self._last_status

        if enable_on and not work_on and self.prev_work_on:
            if self.start_work_mode(boards):
                message = (
                    f"arm work mode moving: button {self.args.arm_work_button}, "
                    f"{self.args.arm_move_duration:.1f}s"
                )
            else:
                message = self._last_status

        if enable_on and enable_on != self.prev_enable_on and not work_on:
            if self.start_initial_mode(boards):
                message = (
                    f"arm initial mode moving: button {self.args.arm_work_button}=0, "
                    f"{self.args.arm_move_duration:.1f}s"
                )
            else:
                message = self._last_status

        if enable_on and encoder_missing_on and not self.prev_encoder_missing_on:
            if self.start_motion(boards, ENCODER_MISSING_LEFT, ENCODER_MISSING_RIGHT):
                message = (
                    f"arm encoder missing moving: button {self.args.arm_encoder_missing_button}, "
                    f"{self.args.arm_move_duration:.1f}s"
                )
            else:
                message = self._last_status

        self.prev_enable_on = enable_on
        self.prev_control_on = control_on
        self.prev_custom_on = custom_on
        self.prev_custom2_on = custom2_on
        self.prev_preset_on = preset_on
        self.prev_work_on = work_on
        self.prev_encoder_missing_on = encoder_missing_on
        return message

    def set_arm_enabled(self, enabled: bool, boards: list[KcanSdkBoard]) -> str:
        self.arm_enabled = enabled
        if not enabled:
            self.master_mode_enabled = False
            self.csv_playback_active = False
        self.motion_start_t = None

        if enabled:
            self.command_left, self.command_right = self.current_positions(boards)
        ok_messages: list[str] = []
        failed: list[str] = []

        for board in boards:
            ok, message = board.set_position_control_enabled(
                self.args.start_node,
                enabled,
                self.args.arm_position_mode,
                self.args.sdo_timeout_ms,
            )
            if ok:
                ok_messages.append(message)
            else:
                failed.append(message)

        if failed:
            self._last_status = f"arm control error: {'; '.join(failed)}"
        else:
            self._last_status = (
                f"arm {'enabled' if enabled else 'disabled'} "
                f"(button {self.args.arm_enable_button})"
            )
        return self._last_status

    def set_master_mode_enabled(self, enabled: bool, boards: list[KcanSdkBoard]) -> str:
        if not self.arm_enabled and enabled:
            self._last_status = (
                f"arm standby: press button {self.args.arm_enable_button} first"
            )
            return self._last_status

        self.master_mode_enabled = enabled
        self.motion_start_t = None
        if enabled:
            self.command_left, self.command_right = self.current_positions(boards)

        self._last_status = (
            f"master arm {'enabled' if enabled else 'disabled'} "
            f"(button {self.args.arm_control_button})"
        )
        return self._last_status

    def start_motion(
        self,
        boards: list[KcanSdkBoard],
        target_left: list[float],
        target_right: list[float],
        duration_sec: float | None = None,
    ) -> bool:
        if not self.arm_enabled:
            self._last_status = (
                f"arm standby: press button {self.args.arm_enable_button} first"
            )
            return False
        self.master_mode_enabled = False
        if not self.command_left or not self.command_right:
            self.command_left, self.command_right = self.current_positions(boards)
        self.motion_start_left = list(self.command_left)
        self.motion_start_right = list(self.command_right)
        self.target_left = self._fit_targets(target_left)
        self.target_right = self._fit_targets(target_right)
        self.motion_duration = max(
            0.01,
            float(self.args.arm_move_duration if duration_sec is None else duration_sec),
        )
        self.motion_start_t = time.monotonic()
        return True

    def start_work_mode(self, boards: list[KcanSdkBoard]) -> bool:
        self.csv_playback_active = False
        return self.start_motion(boards, WORK_MODE_LEFT, WORK_MODE_RIGHT)

    def start_initial_mode(self, boards: list[KcanSdkBoard]) -> bool:
        self.csv_playback_active = False
        return self.start_motion(boards, INITIAL_MODE_LEFT, INITIAL_MODE_RIGHT)

    def start_csv_playback(self, boards: list[KcanSdkBoard]) -> bool:
        if not self.csv_rows:
            self._last_status = f"arm CSV empty or missing: {self.args.arm_csv_path}"
            return False
        self.csv_playback_active = True
        self.csv_index = 0
        return self.start_csv_row_motion(boards)

    def start_csv_row_motion(self, boards: list[KcanSdkBoard]) -> bool:
        row = self.csv_rows[self.csv_index]
        duration, target_left, target_right = row
        started = self.start_motion(boards, target_left, target_right, duration)
        if started:
            self._last_status = (
                f"arm CSV row {self.csv_index + 1}/{len(self.csv_rows)} moving, "
                f"{duration:.2f}s"
            )
        return started

    def update(self, boards: list[KcanSdkBoard]) -> None:
        if not self.arm_enabled:
            return

        now = time.monotonic()
        if now < self.next_command_t:
            return
        self.next_command_t = now + (1.0 / max(1.0, float(self.args.arm_command_hz)))

        if not self.command_left or not self.command_right:
            self.command_left, self.command_right = self.current_positions(boards)

        if self.motion_start_t is not None:
            elapsed = now - self.motion_start_t
            duration = max(0.01, float(self.motion_duration))
            t = max(0.0, min(1.0, elapsed / duration))
            alpha = 3.0 * t * t - 2.0 * t * t * t
            self.command_left = self._lerp(self.motion_start_left, self.target_left, alpha)
            self.command_right = self._lerp(
                self.motion_start_right,
                self.target_right,
                alpha,
            )
            if t >= 1.0:
                self.motion_start_t = None
                if self.csv_playback_active:
                    self.csv_index = (self.csv_index + 1) % len(self.csv_rows)
                    self.start_csv_row_motion(boards)
                else:
                    self._last_status = "arm target reached"
        elif self.master_mode_enabled:
            measured_left, measured_right = self.current_positions(boards)
            self.command_left = self._blend_targets(self.command_left, measured_left)
            self.command_right = self._blend_targets(self.command_right, measured_right)

        for board in boards:
            targets = self.command_left if board.config.name == "Left" else self.command_right
            board.send_position_command(targets, self.args.start_node)

    def current_positions(self, boards: list[KcanSdkBoard]) -> tuple[list[float], list[float]]:
        left = [0.0] * self.args.joint_count
        right = [0.0] * self.args.joint_count
        for board in boards:
            positions = board.positions()
            if board.config.name == "Left":
                left = positions
            elif board.config.name == "Right":
                right = positions
        return left, right

    def _blend_targets(
        self,
        current_targets: list[float],
        measured_targets: list[float],
    ) -> list[float]:
        alpha = min(max(float(MASTER_ARM_TRACK_ALPHA), 0.0), 1.0)
        deadband = max(0.0, float(MASTER_ARM_DEADBAND_RAD))
        blended: list[float] = []
        for current_value, measured_value in zip(
            self._fit_targets(current_targets),
            self._fit_targets(measured_targets),
        ):
            delta = float(measured_value) - float(current_value)
            if abs(delta) <= deadband:
                blended.append(float(current_value))
            else:
                blended.append(float(current_value) + (delta * alpha))
        return blended

    def command_positions(self) -> tuple[list[float], list[float]] | None:
        if not self.arm_enabled:
            return None
        if not self.command_left or not self.command_right:
            return None
        return (
            self._fit_targets(self.command_left),
            self._fit_targets(self.command_right),
        )

    def _fit_targets(self, targets: list[float]) -> list[float]:
        fitted = list(targets[:self.args.joint_count])
        if len(fitted) < self.args.joint_count:
            fitted.extend([0.0] * (self.args.joint_count - len(fitted)))
        return fitted

    def load_csv_rows(
        self,
        path: Path,
    ) -> list[tuple[float, list[float], list[float]]]:
        if not path.exists():
            return []

        rows: list[tuple[float, list[float], list[float]]] = []
        with path.open(newline="") as csv_file:
            reader = csv.DictReader(csv_file)
            required = ["duration_sec"]
            required += [f"left_joint{i}" for i in range(1, self.args.joint_count + 1)]
            required += [f"right_joint{i}" for i in range(1, self.args.joint_count + 1)]
            missing = [name for name in required if name not in (reader.fieldnames or [])]
            if missing:
                self._last_status = f"arm CSV missing columns: {', '.join(missing)}"
                return []

            for line_number, row in enumerate(reader, start=2):
                try:
                    duration = max(0.01, float(row["duration_sec"]))
                    left = [
                        float(row[f"left_joint{i}"])
                        for i in range(1, self.args.joint_count + 1)
                    ]
                    right = [
                        float(row[f"right_joint{i}"])
                        for i in range(1, self.args.joint_count + 1)
                    ]
                except (TypeError, ValueError) as exc:
                    self._last_status = f"arm CSV parse error at line {line_number}: {exc}"
                    return []
                rows.append((duration, left, right))
        return rows

    @staticmethod
    def _button_on(buttons: list[int], button_number: int) -> bool:
        index = int(button_number)
        return 0 <= index < len(buttons) and int(buttons[index]) == 1

    @staticmethod
    def _lerp(start: list[float], target: list[float], alpha: float) -> list[float]:
        return [
            float(start_value) + (float(target_value) - float(start_value)) * alpha
            for start_value, target_value in zip(start, target)
        ]


class MasterMonitorWorker(QtCore.QThread):
    boards_updated = QtCore.pyqtSignal(list)
    status_changed = QtCore.pyqtSignal(str)
    reset_finished = QtCore.pyqtSignal(bool, str)

    def __init__(self, args: argparse.Namespace):
        super().__init__()
        self.args = args
        self._stop = Event()
        self._lock = Lock()
        self._reset_requested = False
        self.arm_controller = ArmJoyCommandController(args)
        self._last_arm_status = ""

    def stop(self) -> None:
        self._stop.set()

    def request_encoder_reset(self) -> None:
        with self._lock:
            self._reset_requested = True

    def _take_reset_request(self) -> bool:
        with self._lock:
            requested = self._reset_requested
            self._reset_requested = False
        return requested

    def _reset_encoders(self, boards: list[KcanSdkBoard]) -> tuple[bool, str]:
        ok_nodes: list[str] = []
        failed: list[str] = []

        for board in boards:
            ok, bad = board.reset_encoders(
                self.args.start_node,
                self.args.reset_index,
                self.args.reset_sub,
                self.args.reset_flag,
                self.args.reset_type,
                self.args.sdo_timeout_ms,
            )
            ok_nodes.extend(f"{board.config.name}:{node_id}" for node_id in ok)
            failed.extend(bad)

        if failed:
            return False, f"reset failed: {', '.join(failed)}"
        return True, f"reset flag sent: {', '.join(ok_nodes)}"

    @staticmethod
    def _read_available(reader, max_samples: int = 8) -> list:
        try:
            samples = reader.take(N=max_samples)
        except TypeError:
            try:
                samples = reader.take(max_samples)
            except TypeError:
                samples = reader.take()
        if samples is None:
            return []
        if isinstance(samples, list):
            return samples
        return list(samples)

    def run(self) -> None:
        global KcanSDK
        boards: list[KcanSdkBoard] = []
        failed = False
        sync_period_sec = None if self.args.no_sync else self.args.sync_ms / 1000.0
        emit_period_sec = self.args.print_ms / 1000.0
        publish_period_sec = 1.0 / self.args.publish_hz

        try:
            if KcanSDK is None:
                KcanSDK = load_kcan_sdk()

            apply_cyclonedds_options(self.args.interface, self.args.peer)
            from cyclonedds.domain import DomainParticipant
            from cyclonedds.pub import DataWriter
            from cyclonedds.sub import DataReader
            from cyclonedds.topic import Topic
            from dds_types import Header_, JointState_, Joy_, Time_, Topics

            participant = DomainParticipant(domain_id=self.args.domain_id)
            topic_joint_state = Topic(participant, Topics.JOINT_STATES, JointState_)
            writer_joint_state = DataWriter(participant, topic_joint_state)
            topic_joy = Topic(participant, Topics.JOY, Joy_)
            reader_joy = DataReader(participant, topic_joy)

            for config in BOARDS:
                board = KcanSdkBoard(config, self.args.joint_count)
                board.connect(
                    send_operational=not self.args.no_operational,
                    sync_period_sec=sync_period_sec,
                )
                boards.append(board)

            self.status_changed.emit(
                f"connected: {len(boards)} boards, sync={'off' if self.args.no_sync else f'{self.args.sync_ms:.1f} ms'}, "
                f"publishing {Topics.JOINT_STATES} @ {self.args.publish_hz:.1f} Hz"
            )

            next_emit_t = 0.0
            next_publish_t = 0.0
            while not self._stop.is_set():
                for board in boards:
                    board.poll()

                if self._take_reset_request():
                    ok, message = self._reset_encoders(boards)
                    self.reset_finished.emit(ok, message)

                for joy_msg in self._read_available(reader_joy):
                    arm_message = self.arm_controller.handle_joy(joy_msg, boards)
                    if arm_message:
                        self.status_changed.emit(arm_message)

                self.arm_controller.update(boards)
                arm_status = self.arm_controller.status()
                if arm_status and arm_status != self._last_arm_status:
                    self._last_arm_status = arm_status
                    self.status_changed.emit(arm_status)

                now = time.monotonic()
                if now >= next_publish_t:
                    wall_now = time.time()
                    sec = int(wall_now)
                    nanosec = int((wall_now - sec) * 1e9)
                    names: list[str] = []
                    positions: list[float] = []
                    command_positions = self.arm_controller.command_positions()

                    if command_positions is not None:
                        left_positions, right_positions = command_positions
                        for arm_name, arm_positions in (
                            ("left", left_positions),
                            ("right", right_positions),
                        ):
                            names.extend(
                                f"{arm_name}_joint{node_id}"
                                for node_id in range(
                                    self.args.start_node,
                                    self.args.start_node + self.args.joint_count,
                                )
                            )
                            positions.extend(arm_positions)
                    else:
                        for board in boards:
                            names.extend(
                                f"{board.config.name.lower()}_joint{node_id}"
                                for node_id in range(
                                    self.args.start_node,
                                    self.args.start_node + self.args.joint_count,
                                )
                            )
                            positions.extend(board.positions())

                    writer_joint_state.write(
                        JointState_(
                            header=Header_(
                                stamp=Time_(sec=sec, nanosec=nanosec),
                                frame_id="base_link",
                            ),
                            name=names,
                            position=positions,
                            velocity=[0.0] * len(positions),
                            effort=[0.0] * len(positions),
                        )
                    )
                    next_publish_t = now + publish_period_sec

                if now >= next_emit_t:
                    self.boards_updated.emit([board.snapshot() for board in boards])
                    next_emit_t = now + emit_period_sec

                time.sleep(0.0005)

        except Exception as exc:
            failed = True
            traceback.print_exc()
            self.status_changed.emit(f"error: {exc}")
        finally:
            if self.arm_controller.arm_enabled and boards:
                try:
                    self.arm_controller.set_arm_enabled(False, boards)
                except Exception:
                    pass
            for board in boards:
                try:
                    board.close()
                except Exception:
                    pass
            if not failed:
                self.status_changed.emit("stopped")


class MasterMonitorWindow(QtWidgets.QWidget):
    def __init__(self, args: argparse.Namespace):
        super().__init__()
        self.args = args
        self.worker = MasterMonitorWorker(args)
        self.worker.boards_updated.connect(self.update_boards)
        self.worker.status_changed.connect(self.set_status)
        self.worker.reset_finished.connect(self.on_reset_finished)

        self.setWindowTitle("KCAN Master Monitor")
        self.resize(640, 300)

        self.status_label = QtWidgets.QLabel("starting...")

        self.table = QtWidgets.QTableWidget(args.joint_count, 5)
        self.table.setHorizontalHeaderLabels(
            ["Node", "Left CAN ID", "Left Pos", "Right CAN ID", "Right Pos"]
        )
        self.table.verticalHeader().setVisible(False)
        header = self.table.horizontalHeader()
        header.setStretchLastSection(False)
        header.setSectionResizeMode(QtWidgets.QHeaderView.Fixed)
        self.table.setColumnWidth(0, 70)
        self.table.setColumnWidth(1, 110)
        self.table.setColumnWidth(2, 135)
        self.table.setColumnWidth(3, 110)
        self.table.setColumnWidth(4, 135)
        self.table.verticalHeader().setDefaultSectionSize(28)
        self.table.setEditTriggers(QtWidgets.QAbstractItemView.NoEditTriggers)
        self.table.setSelectionMode(QtWidgets.QAbstractItemView.NoSelection)
        self.table.setAlternatingRowColors(True)

        for row in range(args.joint_count):
            node_id = args.start_node + row
            can_id = KCAN_TPDO1_BASE + node_id
            self.table.setItem(row, 0, QtWidgets.QTableWidgetItem(str(node_id)))
            self.table.setItem(row, 1, QtWidgets.QTableWidgetItem(f"0x{can_id:03X}"))
            self.table.setItem(row, 2, QtWidgets.QTableWidgetItem("--"))
            self.table.setItem(row, 3, QtWidgets.QTableWidgetItem(f"0x{can_id:03X}"))
            self.table.setItem(row, 4, QtWidgets.QTableWidgetItem("--"))

        self.reset_button = QtWidgets.QPushButton("Encoder Position Reset")
        self.reset_button.clicked.connect(self.reset_encoders)

        top = QtWidgets.QHBoxLayout()
        top.addWidget(self.status_label, 1)
        top.addWidget(self.reset_button)

        layout = QtWidgets.QVBoxLayout(self)
        layout.addLayout(top)
        layout.addWidget(self.table, 1)

        self.worker.start()

    def set_status(self, text: str) -> None:
        self.status_label.setText(text)
        if text.startswith("error:") or text == "stopped":
            self.reset_button.setEnabled(False)

    def update_boards(self, boards: list[dict]) -> None:
        for board_index, board in enumerate(boards):
            pos_col = 2 if board["name"] == "Left" else 4

            for joint_index, row_data in enumerate(board["rows"]):
                row = joint_index
                if not 0 <= row < self.table.rowCount():
                    continue
                value = f"{row_data['position']:+.6f}" if row_data["updated"] else "--"
                item = self.table.item(row, pos_col)
                if item is None:
                    item = QtWidgets.QTableWidgetItem()
                    self.table.setItem(row, pos_col, item)
                item.setText(value)

    def reset_encoders(self) -> None:
        self.reset_button.setEnabled(False)
        self.status_label.setText("sending encoder reset flag...")
        self.worker.request_encoder_reset()

    def on_reset_finished(self, ok: bool, message: str) -> None:
        self.status_label.setText(message)
        self.reset_button.setEnabled(True)
        if not ok:
            QtWidgets.QMessageBox.warning(self, "Encoder reset failed", message)

    def shutdown(self) -> None:
        self.worker.stop()
        self.worker.wait(2000)

    def closeEvent(self, event) -> None:
        self.shutdown()
        event.accept()


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="GUI KCAN master monitor and JointState DDS publisher."
    )
    parser.add_argument(
        "--domain-id",
        type=int,
        default=int(os.environ.get("ROS_DOMAIN_ID", "0")),
        help="DDS domain id (default: ROS_DOMAIN_ID env or 0)",
    )
    parser.add_argument(
        "--interface",
        type=str,
        default=None,
        help="Network interface name/address for CycloneDDS, e.g. lo, eth0, 127.0.0.1",
    )
    parser.add_argument(
        "--peer",
        action="append",
        default=[],
        help="peer IP for CycloneDDS discovery; can be used multiple times",
    )
    parser.add_argument("--joint-count", type=int, default=7)
    parser.add_argument("--start-node", type=int, default=1)
    parser.add_argument("--publish-hz", type=float, default=50.0)
    parser.add_argument("--sync-ms", type=float, default=20.0)
    parser.add_argument("--print-ms", type=float, default=100.0)
    parser.add_argument("--reset-index", type=lambda s: int(s, 0), default=0x3200)
    parser.add_argument("--reset-sub", type=lambda s: int(s, 0), default=0x01)
    parser.add_argument("--reset-flag", type=lambda s: int(s, 0), default=0x00000001)
    parser.add_argument("--reset-type", choices=("u8", "u16", "u32"), default="u8")
    parser.add_argument("--sdo-timeout-ms", type=int, default=300)
    parser.add_argument("--arm-custom-button", type=int, default=ARM_CUSTOM_BUTTON_INDEX)
    parser.add_argument("--arm-custom2-button", type=int, default=ARM_CUSTOM2_BUTTON_INDEX)
    parser.add_argument("--arm-enable-button", type=int, default=ARM_ENABLE_BUTTON_INDEX)
    parser.add_argument("--arm-control-button", type=int, default=ARM_CONTROL_BUTTON_INDEX)
    parser.add_argument("--arm-preset-button", type=int, default=ARM_PRESET_BUTTON_INDEX)
    parser.add_argument("--arm-work-button", type=int, default=ARM_WORK_BUTTON_INDEX)
    parser.add_argument(
        "--arm-encoder-missing-button",
        type=int,
        default=ARM_ENCODER_MISSING_BUTTON_INDEX,
    )
    parser.add_argument("--arm-position-mode", type=int, default=ARM_POSITION_MODE)
    parser.add_argument("--arm-command-hz", type=float, default=50.0)
    parser.add_argument("--arm-move-duration", type=float, default=4.0)
    parser.add_argument(
        "--arm-csv-path",
        type=str,
        default=str(DEFAULT_ARM_CSV_PATH),
        help=(
            "CSV trajectory for button 17 playback. Columns: duration_sec, "
            "left_joint1..left_joint7, right_joint1..right_joint7"
        ),
    )
    parser.add_argument(
        "--no-operational",
        action="store_true",
        help="do not send NMT operational broadcast on start",
    )
    parser.add_argument(
        "--no-sync",
        action="store_true",
        help="do not start periodic SYNC in the SDK",
    )
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    if args.joint_count <= 0:
        raise ValueError("--joint-count must be positive")
    if args.sync_ms <= 0:
        raise ValueError("--sync-ms must be positive")
    if args.print_ms <= 0:
        raise ValueError("--print-ms must be positive")
    if args.publish_hz <= 0:
        raise ValueError("--publish-hz must be positive")
    if args.arm_command_hz <= 0:
        raise ValueError("--arm-command-hz must be positive")
    if args.arm_move_duration <= 0:
        raise ValueError("--arm-move-duration must be positive")

    app = QtWidgets.QApplication(sys.argv)
    window = MasterMonitorWindow(args)
    app.aboutToQuit.connect(window.shutdown)
    signal.signal(signal.SIGTERM, lambda _signum, _frame: app.quit())
    signal.signal(signal.SIGINT, lambda _signum, _frame: app.quit())
    window.show()
    return app.exec_()


if __name__ == "__main__":
    raise SystemExit(main())
