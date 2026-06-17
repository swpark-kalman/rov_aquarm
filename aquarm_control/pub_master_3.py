#!/usr/bin/env python3
#python3.10 pub_master.py --interface 192.168.2.26 --peer 192.168.2.100
#python3 sub_master.py --interface 192.168.2.100 --peer 192.168.2.26

from __future__ import annotations

import argparse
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
GRIPPER_DIAL_MIN = -22.0
GRIPPER_DIAL_MAX = 22.0
DEFAULT_JOINT_STATES_TOPIC = "rt/joint_states"
DEFAULT_DDS_INTERFACE = "192.168.2.1"
DEFAULT_DDS_PEERS = ["192.168.2.100"]
RUNNING = Event()
RUNNING.set()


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


def on_signal(_signum, _frame) -> None:
    RUNNING.clear()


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
    start_node: int
    joint_count: int
    sdk: object = field(init=False)
    sdk_joint_count: int = field(init=False)
    joints: list[JointValue] = field(init=False)
    processor: FirmwareEncoderProcessor = field(init=False)
    connected: bool = False
    sync_started: bool = False

    def __post_init__(self) -> None:
        self.sdk_joint_count = self.start_node + self.joint_count - 1
        self.joints = [JointValue() for _ in range(self.joint_count)]
        self.processor = FirmwareEncoderProcessor(self.sdk_joint_count)
        self.sdk = KcanSDK(self.sdk_joint_count)

    def connect(
        self,
        send_operational: bool,
        sync_period_sec: float | None,
    ) -> None:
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

        for row_idx in range(self.joint_count):
            node_id = self.start_node + row_idx
            sdk_idx = node_id - 1
            if not bool(self.sdk.is_joint_updated(sdk_idx)):
                continue

            raw_position = float(positions[sdk_idx]) if sdk_idx < len(positions) else 0.0
            self.set_joint(row_idx, node_id, raw_position, now)

    def set_joint(self, row_idx: int, node_id: int, raw_position: float, now: float) -> None:
        processed_position = self.processor.process(node_id, raw_position)
        self.joints[row_idx] = JointValue(
            raw_position=raw_position,
            position=processed_position,
            updated=True,
            stamp=now,
        )

    def updated_count(self) -> int:
        return sum(1 for joint in self.joints if joint.updated)

    def snapshot(self) -> dict:
        rows = []
        for row_idx, joint in enumerate(self.joints):
            node_id = self.start_node + row_idx
            rows.append(
                {
                    "board": self.config.name,
                    "node": node_id,
                    "can_id": KCAN_TPDO1_BASE + node_id,
                    "raw_position": joint.raw_position,
                    "position": joint.position,
                    "updated": joint.updated,
                }
            )
        return {
            "name": self.config.name,
            "rows": rows,
            "updated_count": self.updated_count(),
            "joint_count": self.joint_count,
        }

    def positions(self) -> list[float]:
        return [joint.position if joint.updated else 0.0 for joint in self.joints]

    def missing_nodes(self) -> list[int]:
        return [
            self.start_node + row_idx
            for row_idx, joint in enumerate(self.joints)
            if not joint.updated
        ]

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
    BoardConfig("Left", "192.168.2.10", 21000, 21001),
    BoardConfig("Right", "192.168.2.11", 22000, 22001),
)


class MasterMonitorWorker(QtCore.QThread):
    boards_updated = QtCore.pyqtSignal(list)
    status_changed = QtCore.pyqtSignal(str)
    reset_finished = QtCore.pyqtSignal(bool, str)
    nmt_stop_finished = QtCore.pyqtSignal(bool, str)

    def __init__(self, args: argparse.Namespace):
        super().__init__()
        self.args = args
        self._stop = Event()
        self._lock = Lock()
        self._reset_requested = False
        self._nmt_stop_requested = False
        self._gripper_mode = args.gripper_mode
        self._gripper_dial_value = args.gripper_dial_value
        self._topic_name = args.topic
        self._topic_requested: str | None = None

    def stop(self) -> None:
        self._stop.set()

    def request_encoder_reset(self) -> None:
        with self._lock:
            self._reset_requested = True

    def request_nmt_stop(self) -> None:
        with self._lock:
            self._nmt_stop_requested = True

    def set_gripper_mode(self, mode: str) -> None:
        with self._lock:
            self._gripper_mode = mode

    def set_gripper_dial_value(self, value: float) -> None:
        value = min(max(float(value), GRIPPER_DIAL_MIN), GRIPPER_DIAL_MAX)
        with self._lock:
            self._gripper_dial_value = value

    def request_topic(self, topic_name: str) -> None:
        topic_name = topic_name.strip()
        if not topic_name:
            return
        with self._lock:
            self._topic_requested = topic_name

    def _take_reset_request(self) -> bool:
        with self._lock:
            requested = self._reset_requested
            self._reset_requested = False
        return requested

    def _take_nmt_stop_request(self) -> bool:
        with self._lock:
            requested = self._nmt_stop_requested
            self._nmt_stop_requested = False
        return requested

    def _take_topic_request(self) -> str | None:
        with self._lock:
            requested = self._topic_requested
            self._topic_requested = None
        return requested

    def _gripper_control(self) -> tuple[str, float]:
        with self._lock:
            return self._gripper_mode, self._gripper_dial_value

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

    def _send_nmt_stop(self, boards: list[KcanSdkBoard]) -> tuple[bool, str]:
        ok_boards: list[str] = []
        failed: list[str] = []

        for board in boards:
            ok = bool(board.sdk.send_stop(0x00))
            if ok:
                ok_boards.append(board.config.name)
            else:
                failed.append(board.config.name)
            time.sleep(0.002)

        if failed:
            return False, f"NMT stop failed: {', '.join(failed)}"
        return True, f"NMT stop sent: {', '.join(ok_boards)}"

    def _apply_gripper_control(self, positions: list[float]) -> list[float]:
        mode, dial_value = self._gripper_control()
        if mode != "dial":
            return positions

        node_offset = GRIPPER_NODE_ID - self.args.start_node
        if 0 <= node_offset < self.args.joint_count:
            board_count = 2
            for board_index in range(board_count):
                idx = (board_index * self.args.joint_count) + node_offset
                if 0 <= idx < len(positions):
                    positions[idx] = dial_value
        return positions

    def run(self) -> None:
        global KcanSDK
        boards: list[KcanSdkBoard] = []
        failed = False
        sync_period_sec = None if self.args.no_sync else self.args.sync_ms / 1000.0
        emit_period_sec = self.args.print_ms / 1000.0
        publish_period_sec = 1.0 / self.args.publish_hz
        publish_count = 0
        last_tx_preview = "no tx yet"
        last_missing = ""

        try:
            if KcanSDK is None:
                KcanSDK = load_kcan_sdk()

            apply_cyclonedds_options(self.args.interface, self.args.peer)
            from cyclonedds.domain import DomainParticipant
            from cyclonedds.pub import DataWriter
            from cyclonedds.topic import Topic
            from dds_types import Header_, JointState_, Time_

            participant = DomainParticipant(domain_id=self.args.domain_id)
            topic_name = self._topic_name
            topic_joint_state = Topic(participant, topic_name, JointState_)
            writer_joint_state = DataWriter(participant, topic_joint_state)

            for config in BOARDS:
                board = KcanSdkBoard(config, self.args.start_node, self.args.joint_count)
                board.connect(
                    send_operational=not self.args.no_operational,
                    sync_period_sec=sync_period_sec,
                )
                boards.append(board)

            board_text = ", ".join(
                f"{board.config.name}={board.config.ip}:{board.config.remote_port}/local{board.config.local_port}"
                for board in boards
            )
            self.status_changed.emit(
                f"connected: {len(boards)} boards, sync={'off' if self.args.no_sync else f'{self.args.sync_ms:.1f} ms'}, "
                f"publishing {topic_name} @ {self.args.publish_hz:.1f} Hz, {board_text}"
            )

            next_emit_t = 0.0
            next_publish_t = 0.0
            while not self._stop.is_set():
                for board in boards:
                    board.poll()

                if self._take_reset_request():
                    ok, message = self._reset_encoders(boards)
                    self.reset_finished.emit(ok, message)

                if self._take_nmt_stop_request():
                    ok, message = self._send_nmt_stop(boards)
                    self.nmt_stop_finished.emit(ok, message)

                requested_topic = self._take_topic_request()
                if requested_topic and requested_topic != topic_name:
                    topic_name = requested_topic
                    topic_joint_state = Topic(participant, topic_name, JointState_)
                    writer_joint_state = DataWriter(participant, topic_joint_state)
                    self.status_changed.emit(
                        f"publishing {topic_name} @ {self.args.publish_hz:.1f} Hz"
                    )

                now = time.monotonic()
                if now >= next_publish_t:
                    wall_now = time.time()
                    sec = int(wall_now)
                    nanosec = int((wall_now - sec) * 1e9)
                    names: list[str] = []
                    positions: list[float] = []
                    missing: list[str] = []

                    for board in boards:
                        missing.extend(
                            f"{board.config.name}:{node_id}"
                            for node_id in board.missing_nodes()
                        )
                        names.extend(
                            f"{board.config.name.lower()}_joint{node_id}"
                            for node_id in range(
                                self.args.start_node,
                                self.args.start_node + self.args.joint_count,
                            )
                        )
                        positions.extend(board.positions())

                    last_missing = ", ".join(missing)
                    positions = self._apply_gripper_control(positions)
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
                    publish_count += 1
                    left_first = positions[0] if positions else 0.0
                    right_first_idx = self.args.joint_count
                    right_first = (
                        positions[right_first_idx]
                        if right_first_idx < len(positions)
                        else 0.0
                    )
                    last_tx_preview = (
                        f"tx={publish_count} L1={left_first:+.5f} "
                        f"R1={right_first:+.5f}"
                    )
                    next_publish_t = now + publish_period_sec

                if now >= next_emit_t:
                    snapshots = [board.snapshot() for board in boards]
                    self.boards_updated.emit(snapshots)
                    counts = ", ".join(
                        f"{item['name']} {item['updated_count']}/{item['joint_count']}"
                        for item in snapshots
                    )
                    if last_missing:
                        self.status_changed.emit(
                            f"rx missing: {last_missing}; {counts}, {last_tx_preview}"
                        )
                    else:
                        self.status_changed.emit(
                            f"publishing {topic_name} @ {self.args.publish_hz:.1f} Hz, "
                            f"{counts}, {last_tx_preview}"
                        )
                    next_emit_t = now + emit_period_sec

                time.sleep(0.0005)

        except Exception as exc:
            failed = True
            traceback.print_exc()
            self.status_changed.emit(f"error: {exc}")
        finally:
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
        self.worker.nmt_stop_finished.connect(self.on_nmt_stop_finished)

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
        self.nmt_stop_button = QtWidgets.QPushButton("NMT Stop")
        self.nmt_stop_button.clicked.connect(self.nmt_stop)

        self.mode_combo = QtWidgets.QComboBox()
        self.mode_combo.addItem("Encoder", "encoder")
        self.mode_combo.addItem("Dial", "dial")
        initial_mode_index = self.mode_combo.findData(args.gripper_mode)
        if initial_mode_index >= 0:
            self.mode_combo.setCurrentIndex(initial_mode_index)
        self.mode_combo.currentIndexChanged.connect(self.on_mode_changed)

        self.dial_spin = QtWidgets.QDoubleSpinBox()
        self.dial_spin.setRange(GRIPPER_DIAL_MIN, GRIPPER_DIAL_MAX)
        self.dial_spin.setDecimals(3)
        self.dial_spin.setSingleStep(0.1)
        self.dial_spin.setValue(args.gripper_dial_value)
        self.dial_spin.valueChanged.connect(self.on_dial_spin_changed)

        self.dial = QtWidgets.QSlider(QtCore.Qt.Horizontal)
        self.dial.setRange(int(GRIPPER_DIAL_MIN * 100), int(GRIPPER_DIAL_MAX * 100))
        self.dial.setSingleStep(10)
        self.dial.setPageStep(100)
        self.dial.setMinimumWidth(180)
        self.dial.setValue(int(args.gripper_dial_value * 100))
        self.dial.valueChanged.connect(self.on_dial_changed)

        self.topic_edit = QtWidgets.QLineEdit(args.topic)
        self.topic_apply_button = QtWidgets.QPushButton("Apply Topic")
        self.topic_apply_button.clicked.connect(self.apply_topic)

        top = QtWidgets.QHBoxLayout()
        top.addWidget(self.status_label, 1)
        top.addWidget(self.reset_button)
        top.addWidget(self.nmt_stop_button)

        controls = QtWidgets.QHBoxLayout()
        controls.addWidget(QtWidgets.QLabel("Gripper"))
        controls.addWidget(self.mode_combo)
        controls.addWidget(self.dial_spin)
        controls.addWidget(self.dial)
        controls.addWidget(QtWidgets.QLabel("Topic"))
        controls.addWidget(self.topic_edit, 1)
        controls.addWidget(self.topic_apply_button)

        layout = QtWidgets.QVBoxLayout(self)
        layout.addLayout(top)
        layout.addLayout(controls)
        layout.addWidget(self.table, 1)

        self.on_mode_changed()

        self.worker.start()

    def set_status(self, text: str) -> None:
        self.status_label.setText(text)
        if text.startswith("error:") or text == "stopped":
            self.reset_button.setEnabled(False)
            self.nmt_stop_button.setEnabled(False)

    def update_boards(self, boards: list[dict]) -> None:
        for board_index, board in enumerate(boards):
            pos_col = 2 if board["name"] == "Left" else 4

            for row_data in board["rows"]:
                row = int(row_data["node"]) - self.args.start_node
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

    def nmt_stop(self) -> None:
        self.nmt_stop_button.setEnabled(False)
        self.status_label.setText("sending NMT stop...")
        self.worker.request_nmt_stop()

    def on_mode_changed(self, *_args) -> None:
        mode = self.mode_combo.currentData()
        dial_enabled = mode == "dial"
        self.dial.setEnabled(dial_enabled)
        self.dial_spin.setEnabled(dial_enabled)
        self.worker.set_gripper_mode(mode)

    def on_dial_changed(self, value: int) -> None:
        dial_value = value / 100.0
        self.dial_spin.blockSignals(True)
        self.dial_spin.setValue(dial_value)
        self.dial_spin.blockSignals(False)
        self.worker.set_gripper_dial_value(dial_value)

    def on_dial_spin_changed(self, value: float) -> None:
        self.dial.blockSignals(True)
        self.dial.setValue(int(value * 100))
        self.dial.blockSignals(False)
        self.worker.set_gripper_dial_value(value)

    def apply_topic(self) -> None:
        topic_name = self.topic_edit.text().strip()
        if not topic_name:
            QtWidgets.QMessageBox.warning(self, "Topic required", "Topic name is empty.")
            return
        self.worker.request_topic(topic_name)
        self.status_label.setText(f"switching topic to {topic_name}...")

    def on_reset_finished(self, ok: bool, message: str) -> None:
        self.status_label.setText(message)
        self.reset_button.setEnabled(True)
        if not ok:
            QtWidgets.QMessageBox.warning(self, "Encoder reset failed", message)

    def on_nmt_stop_finished(self, ok: bool, message: str) -> None:
        self.status_label.setText(message)
        self.nmt_stop_button.setEnabled(True)
        if not ok:
            QtWidgets.QMessageBox.warning(self, "NMT stop failed", message)

    def closeEvent(self, event) -> None:
        self.worker.stop()
        self.worker.wait(2000)
        event.accept()


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="GUI KCAN master monitor and JointState DDS publisher."
    )
    parser.add_argument(
        "--domain-id",
        type=int,
        default=3,
        help="DDS domain id (default: 0)",
    )
    parser.add_argument(
        "--interface",
        type=str,
        default=DEFAULT_DDS_INTERFACE,
        help=(
            "Network interface name/address for CycloneDDS "
            f"(default: {DEFAULT_DDS_INTERFACE})"
        ),
    )
    parser.add_argument(
        "--peer",
        action="append",
        default=None,
        help=(
            "peer IP for CycloneDDS discovery; can be used multiple times "
            f"(default: {', '.join(DEFAULT_DDS_PEERS)})"
        ),
    )
    parser.add_argument("--joint-count", type=int, default=7)
    parser.add_argument("--start-node", type=int, default=1)
    parser.add_argument("--topic", default=DEFAULT_JOINT_STATES_TOPIC)
    parser.add_argument("--publish-hz", type=float, default=50.0)
    parser.add_argument("--sync-ms", type=float, default=20.0)
    parser.add_argument("--print-ms", type=float, default=100.0)
    parser.add_argument("--gripper-mode", choices=("encoder", "dial"), default="encoder")
    parser.add_argument("--gripper-dial-value", type=float, default=0.0)
    parser.add_argument("--reset-index", type=lambda s: int(s, 0), default=0x2101)
    parser.add_argument("--reset-sub", type=lambda s: int(s, 0), default=0x01)
    parser.add_argument("--reset-flag", type=lambda s: int(s, 0), default=0x00000001)
    parser.add_argument("--reset-type", choices=("u8", "u16", "u32"), default="u32")
    parser.add_argument("--sdo-timeout-ms", type=int, default=300)
    parser.add_argument(
        "--no-operational",
        action="store_true",
        help="do not send NMT operational on start",
    )
    parser.add_argument(
        "--no-sync",
        action="store_true",
        help="do not start periodic SYNC in the SDK",
    )
    args = parser.parse_args()
    if args.peer is None:
        args.peer = list(DEFAULT_DDS_PEERS)
    return args


def main() -> int:
    args = parse_args()
    if args.start_node <= 0:
        raise ValueError("--start-node must be positive")
    if args.joint_count <= 0:
        raise ValueError("--joint-count must be positive")
    if not args.topic.strip():
        raise ValueError("--topic must not be empty")
    if not GRIPPER_DIAL_MIN <= args.gripper_dial_value <= GRIPPER_DIAL_MAX:
        raise ValueError(
            f"--gripper-dial-value must be between {GRIPPER_DIAL_MIN} and {GRIPPER_DIAL_MAX}"
        )
    if args.sync_ms <= 0:
        raise ValueError("--sync-ms must be positive")
    if args.print_ms <= 0:
        raise ValueError("--print-ms must be positive")
    if args.publish_hz <= 0:
        raise ValueError("--publish-hz must be positive")
    app = QtWidgets.QApplication(sys.argv)
    window = MasterMonitorWindow(args)
    window.show()
    return app.exec_()


if __name__ == "__main__":
    raise SystemExit(main())
