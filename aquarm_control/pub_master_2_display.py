#!/usr/bin/env python3
from __future__ import annotations

import argparse
import csv
import html
import math
import os
import signal
import sys
import time
from pathlib import Path
from threading import Event, Lock

ROOT = Path(__file__).resolve().parent
JOINT_COUNT = 7
SLIDER_SCALE = 100
DEFAULT_SLIDER_RANGE_RAD = 24.0
CSV_TIMER_MS = 20
RIGHT_FEEDBACK_TOPIC = "rt/aquarm/joint_states"
LEFT_FEEDBACK_TOPIC = "rt/aquarm2/joint_states"
DEFAULT_CUSTOM2_CSV_PATH = ROOT / "arm_motion_positions.csv"
DEFAULT_LEFT_POSE = [0.0, 1.57, 0.0, 0.0, 0.0, 0.0, 0.0]
DEFAULT_RIGHT_POSE = [0.0, -1.57, 0.0, 0.0, 0.0, 0.0, 0.0]
WORK_LEFT_POSE = [-1.57, 1.57, 0.0, 0.0, 0.0, 0.0, 0.0]
WORK_RIGHT_POSE = [1.57, -1.57, 0.0, 0.0, 0.0, 0.0, 0.0]
DRIVE_LEFT_POSE = [-4.71, 1.57, 3.14, 0.0, -3.14, 0.0, 0.0]
DRIVE_RIGHT_POSE = [4.71, -1.57, -3.14, 0.0, 3.14, 0.0, 0.0]
CUSTOM1_LEFT_POSE = [-1.67, 1.37, -1.0, 0.0, -0.5, 0.0, 0.0]
CUSTOM1_RIGHT_POSE = [1.67, -1.37, 1.0, 0.0, 0.5, 0.0, 0.0]
CUSTOM2_LEFT_POSE = [0.0, 1.57, 0.0, 0.0, 0.0, 0.0, 0.0]
CUSTOM2_RIGHT_POSE = [0.0, -1.57, 0.0, 0.0, 0.0, 0.0, 0.0]


def load_qt():
    try:
        from PyQt5 import QtCore, QtWidgets

        return QtCore, QtWidgets
    except ImportError as exc:
        raise RuntimeError(
            "PyQt5 is required. Install it with: python3 -m pip install PyQt5"
        ) from exc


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


def fit_targets(values: list[float], joint_count: int) -> list[float]:
    fitted = list(values[:joint_count])
    if len(fitted) < joint_count:
        fitted.extend([0.0] * (joint_count - len(fitted)))
    return fitted


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description=(
            "Slider GUI publisher for the robot-side KCAN DDS bridge. "
            "Publishes left_joint*/right_joint* to rt/joint_states."
        )
    )
    parser.add_argument(
        "--domain-id",
        type=int,
        default=int(os.environ.get("ROS_DOMAIN_ID", "55")),
        help="DDS domain id. Must match robot bridge --domain-id.",
    )
    parser.add_argument(
        "--interface",
        type=str,
        default=None,
        help="CycloneDDS network interface/address, e.g. 169.254.100.5",
    )
    parser.add_argument(
        "--peer",
        action="append",
        default=[],
        help="CycloneDDS peer IP. Can be used multiple times.",
    )
    parser.add_argument("--joint-count", type=int, default=JOINT_COUNT)
    parser.add_argument("--publish-hz", type=float, default=50.0)
    parser.add_argument("--slider-range", type=float, default=DEFAULT_SLIDER_RANGE_RAD)
    parser.add_argument(
        "--custom2-csv-path",
        type=str,
        default=str(DEFAULT_CUSTOM2_CSV_PATH),
        help="CSV trajectory path for Custom Mode 2.",
    )
    parser.add_argument(
        "--custom2-speed",
        type=float,
        default=1.0,
        help="Custom Mode 2 CSV speed multiplier. 2.0 plays twice as fast.",
    )
    return parser.parse_args()


def smoothstep(t: float) -> float:
    return t * t * (3.0 - 2.0 * t)


def load_csv_rows(path: Path, joint_count: int) -> list[tuple[float, list[float], list[float]]]:
    if not path.exists():
        raise FileNotFoundError(f"CSV not found: {path}")

    rows: list[tuple[float, list[float], list[float]]] = []
    with path.open(newline="") as csv_file:
        reader = csv.DictReader(csv_file)
        required = ["duration_sec"]
        required += [f"left_joint{i}" for i in range(1, joint_count + 1)]
        required += [f"right_joint{i}" for i in range(1, joint_count + 1)]
        missing = [name for name in required if name not in (reader.fieldnames or [])]
        if missing:
            raise ValueError(f"CSV missing columns: {', '.join(missing)}")

        for line_number, row in enumerate(reader, start=2):
            try:
                duration = max(0.01, float(row["duration_sec"]))
                left = [
                    float(row[f"left_joint{i}"])
                    for i in range(1, joint_count + 1)
                ]
                right = [
                    float(row[f"right_joint{i}"])
                    for i in range(1, joint_count + 1)
                ]
            except (TypeError, ValueError) as exc:
                raise ValueError(f"CSV parse error at line {line_number}: {exc}") from exc
            rows.append((duration, left, right))

    return rows


class DdsSliderPublisher(QtCore.QThread):
    status_changed = QtCore.pyqtSignal(str)
    publish_enabled_changed = QtCore.pyqtSignal(bool)
    feedback_changed = QtCore.pyqtSignal(str, list)

    def __init__(self, args: argparse.Namespace):
        super().__init__()
        self.args = args
        self._stop = Event()
        self._lock = Lock()
        self._publish_requested = False
        self._left_targets = fit_targets(DEFAULT_LEFT_POSE, args.joint_count)
        self._right_targets = fit_targets(DEFAULT_RIGHT_POSE, args.joint_count)

    def stop(self) -> None:
        self._stop.set()

    def request_publish_enabled(self, enabled: bool) -> None:
        with self._lock:
            self._publish_requested = bool(enabled)

    def set_target(self, arm_name: str, joint_index: int, value: float) -> None:
        with self._lock:
            targets = self._left_targets if arm_name == "Left" else self._right_targets
            if 0 <= joint_index < len(targets):
                targets[joint_index] = float(value)

    def set_targets(self, left: list[float], right: list[float]) -> None:
        with self._lock:
            self._left_targets = fit_targets(left, self.args.joint_count)
            self._right_targets = fit_targets(right, self.args.joint_count)

    def _snapshot(self) -> tuple[bool, list[float], list[float]]:
        with self._lock:
            return (
                self._publish_requested,
                list(self._left_targets),
                list(self._right_targets),
            )

    def _make_joint_state(self, JointState_, Header_, Time_, left, right):
        now_ns = time.time_ns()
        stamp = Time_(sec=now_ns // 1_000_000_000, nanosec=now_ns % 1_000_000_000)
        names = [f"left_joint{i}" for i in range(1, self.args.joint_count + 1)]
        names += [f"right_joint{i}" for i in range(1, self.args.joint_count + 1)]
        positions = [float(v) for v in left] + [float(v) for v in right]
        return JointState_(
            header=Header_(stamp=stamp, frame_id="base_link"),
            name=names,
            position=positions,
            velocity=[0.0] * len(positions),
            effort=[0.0] * len(positions),
        )

    @staticmethod
    def _read_feedback(reader) -> list[float] | None:
        for msg in reader.take(N=16):
            return [float(v) for v in list(msg.position)]
        return None

    def run(self) -> None:
        try:
            os.environ.setdefault("RMW_IMPLEMENTATION", "rmw_cyclonedds_cpp")
            os.environ["ROS_DOMAIN_ID"] = str(self.args.domain_id)
            apply_cyclonedds_options(self.args.interface, self.args.peer)

            from cyclonedds.domain import DomainParticipant
            from cyclonedds.pub import DataWriter
            from cyclonedds.sub import DataReader
            from cyclonedds.topic import Topic
            from dds_types import Header_, JointState_, Time_, Topics

            participant = DomainParticipant(domain_id=self.args.domain_id)
            command_topic = Topic(participant, Topics.JOINT_STATES, JointState_)
            writer = DataWriter(participant, command_topic)
            left_feedback_topic = Topic(participant, LEFT_FEEDBACK_TOPIC, JointState_)
            right_feedback_topic = Topic(participant, RIGHT_FEEDBACK_TOPIC, JointState_)
            left_feedback_reader = DataReader(participant, left_feedback_topic)
            right_feedback_reader = DataReader(participant, right_feedback_topic)

            publish_period = 1.0 / max(1.0, float(self.args.publish_hz))
            next_publish_t = 0.0
            enabled = False
            count = 0
            self.status_changed.emit(
                f"ready: DDS domain {self.args.domain_id}, topic {Topics.JOINT_STATES}"
            )

            while not self._stop.is_set():
                requested, left_targets, right_targets = self._snapshot()
                if requested != enabled:
                    enabled = requested
                    self.publish_enabled_changed.emit(enabled)
                    self.status_changed.emit(
                        "publishing slider targets"
                        if enabled
                        else "publish paused; robot bridge keeps last received target"
                    )

                feedback = self._read_feedback(left_feedback_reader)
                if feedback is not None:
                    self.feedback_changed.emit("Left", feedback)
                feedback = self._read_feedback(right_feedback_reader)
                if feedback is not None:
                    self.feedback_changed.emit("Right", feedback)

                now = time.monotonic()
                if enabled and now >= next_publish_t:
                    writer.write(
                        self._make_joint_state(
                            JointState_,
                            Header_,
                            Time_,
                            left_targets,
                            right_targets,
                        )
                    )
                    count += 1
                    if count % max(1, int(self.args.publish_hz)) == 0:
                        self.status_changed.emit(
                            f"publishing @ {self.args.publish_hz:.1f} Hz, tx={count}"
                        )
                    next_publish_t = now + publish_period

                time.sleep(0.001)

        except Exception as exc:
            self.status_changed.emit(f"error: {exc}")
            self.publish_enabled_changed.emit(False)


class SliderControlWindow(QtWidgets.QWidget):
    def __init__(self, args: argparse.Namespace):
        super().__init__()
        self.args = args
        self.worker = DdsSliderPublisher(args)
        self.worker.status_changed.connect(self.set_status)
        self.worker.publish_enabled_changed.connect(self.set_publish_enabled_state)
        self.worker.feedback_changed.connect(self.update_feedback)
        self.slider_limit = int(float(args.slider_range) * SLIDER_SCALE)
        self.sliders = {}
        self.target_labels = {}
        self.feedback_labels = {}
        self._closing = False
        self.csv_rows: list[tuple[float, list[float], list[float]]] = []
        self.csv_index = 0
        self.csv_start_t = 0.0
        self.csv_duration = 0.0
        self.csv_start_left: list[float] = []
        self.csv_start_right: list[float] = []
        self.csv_target_left: list[float] = []
        self.csv_target_right: list[float] = []
        self.csv_running = False
        self.csv_loop_count = 0
        self.csv_timer = QtCore.QTimer(self)
        self.csv_timer.timeout.connect(self.step_custom2_csv)

        self.setWindowTitle("pub_master_2 DDS Slider Control")
        self.resize(1040, 540)

        self.status_label = QtWidgets.QLabel("starting...")
        self.status_label.setWordWrap(True)

        self.start_button = QtWidgets.QPushButton("Start Publish")
        self.start_button.clicked.connect(lambda: self.worker.request_publish_enabled(True))

        self.pause_button = QtWidgets.QPushButton("Pause Publish")
        self.pause_button.clicked.connect(lambda: self.worker.request_publish_enabled(False))
        self.pause_button.setEnabled(False)

        self.zero_button = QtWidgets.QPushButton("All Zero")
        self.zero_button.clicked.connect(self.set_all_zero)

        self.default_button = QtWidgets.QPushButton("Default Pose")
        self.default_button.clicked.connect(self.set_default_pose)

        self.work_button = QtWidgets.QPushButton("Work Mode")
        self.work_button.clicked.connect(self.set_work_mode)

        self.drive_button = QtWidgets.QPushButton("Drive Mode")
        self.drive_button.clicked.connect(self.set_drive_mode)

        self.custom1_button = QtWidgets.QPushButton("Custom Mode 1")
        self.custom1_button.clicked.connect(self.set_custom1_mode)

        self.custom2_button = QtWidgets.QPushButton("Custom Mode 2 CSV")
        self.custom2_button.clicked.connect(self.toggle_custom2_csv)

        button_row = QtWidgets.QHBoxLayout()
        button_row.addWidget(self.start_button)
        button_row.addWidget(self.pause_button)
        button_row.addStretch(1)
        button_row.addWidget(self.work_button)
        button_row.addWidget(self.drive_button)
        button_row.addWidget(self.custom1_button)
        button_row.addWidget(self.custom2_button)
        button_row.addWidget(self.default_button)
        button_row.addWidget(self.zero_button)

        arm_row = QtWidgets.QHBoxLayout()
        arm_row.addWidget(self._build_arm_group("Left"), 1)
        arm_row.addWidget(self._build_arm_group("Right"), 1)

        layout = QtWidgets.QVBoxLayout(self)
        layout.addWidget(self.status_label)
        layout.addLayout(button_row)
        layout.addLayout(arm_row, 1)

        self.set_default_pose()
        self.worker.start()

    def _build_arm_group(self, arm_name: str):
        group = QtWidgets.QGroupBox(f"{arm_name} Arm")
        grid = QtWidgets.QGridLayout(group)
        grid.setColumnStretch(1, 1)

        for col, text in enumerate(("Node", "Target", "target rad", "target deg", "fb rad")):
            label = QtWidgets.QLabel(text)
            label.setAlignment(QtCore.Qt.AlignCenter)
            grid.addWidget(label, 0, col)

        for joint_index in range(self.args.joint_count):
            node_id = joint_index + 1

            node_label = QtWidgets.QLabel(str(node_id))
            node_label.setAlignment(QtCore.Qt.AlignCenter)

            slider = QtWidgets.QSlider(QtCore.Qt.Horizontal)
            slider.setRange(-self.slider_limit, self.slider_limit)
            slider.setSingleStep(1)
            slider.setPageStep(1)
            slider.valueChanged.connect(
                lambda raw, arm=arm_name, idx=joint_index: self.on_slider_changed(
                    arm,
                    idx,
                    raw,
                )
            )

            rad_label = QtWidgets.QLabel("0.000")
            rad_label.setMinimumWidth(86)
            rad_label.setAlignment(QtCore.Qt.AlignRight | QtCore.Qt.AlignVCenter)

            deg_label = QtWidgets.QLabel("0.0")
            deg_label.setMinimumWidth(78)
            deg_label.setAlignment(QtCore.Qt.AlignRight | QtCore.Qt.AlignVCenter)

            feedback_label = QtWidgets.QLabel("--")
            feedback_label.setMinimumWidth(86)
            feedback_label.setAlignment(QtCore.Qt.AlignRight | QtCore.Qt.AlignVCenter)

            row = joint_index + 1
            grid.addWidget(node_label, row, 0)
            grid.addWidget(slider, row, 1)
            grid.addWidget(rad_label, row, 2)
            grid.addWidget(deg_label, row, 3)
            grid.addWidget(feedback_label, row, 4)

            self.sliders[(arm_name, joint_index)] = slider
            self.target_labels[(arm_name, joint_index)] = (rad_label, deg_label)
            self.feedback_labels[(arm_name, joint_index)] = feedback_label

        return group

    def set_status(self, text: str) -> None:
        self.status_label.setText(text)

    def set_publish_enabled_state(self, enabled: bool) -> None:
        self.start_button.setEnabled(not enabled)
        self.pause_button.setEnabled(enabled)

    def on_slider_changed(self, arm_name: str, joint_index: int, raw_value: int) -> None:
        value = raw_value / SLIDER_SCALE
        rad_label, deg_label = self.target_labels[(arm_name, joint_index)]
        rad_label.setText(f"{value:+.3f}")
        deg_label.setText(f"{math.degrees(value):+.1f}")
        self.worker.set_target(arm_name, joint_index, value)

    def update_feedback(self, arm_name: str, values: list[float]) -> None:
        for joint_index, value in enumerate(values[: self.args.joint_count]):
            label = self.feedback_labels.get((arm_name, joint_index))
            if label is not None:
                label.setText(f"{float(value):+.3f}")

    def set_slider_values(self, arm_name: str, values: list[float]) -> None:
        for joint_index, value in enumerate(fit_targets(values, self.args.joint_count)):
            slider = self.sliders.get((arm_name, joint_index))
            if slider is None:
                continue
            slider.setValue(
                int(max(-self.slider_limit, min(self.slider_limit, value * SLIDER_SCALE)))
            )

    def current_targets(self) -> tuple[list[float], list[float]]:
        left = []
        right = []
        for joint_index in range(self.args.joint_count):
            left_slider = self.sliders.get(("Left", joint_index))
            right_slider = self.sliders.get(("Right", joint_index))
            left.append(left_slider.value() / SLIDER_SCALE if left_slider else 0.0)
            right.append(right_slider.value() / SLIDER_SCALE if right_slider else 0.0)
        return left, right

    def apply_targets(self, left: list[float], right: list[float]) -> None:
        self.set_slider_values("Left", left)
        self.set_slider_values("Right", right)
        self.worker.set_targets(left, right)

    def stop_custom2_csv(self, update_status: bool = True) -> None:
        self.csv_running = False
        if self.csv_timer.isActive():
            self.csv_timer.stop()
        self.custom2_button.setText("Custom Mode 2 CSV")
        if update_status:
            self.set_status("custom mode 2 CSV stopped")

    def set_default_pose(self) -> None:
        self.stop_custom2_csv(update_status=False)
        self.apply_targets(DEFAULT_LEFT_POSE, DEFAULT_RIGHT_POSE)
        self.set_status("default pose loaded into sliders")

    def set_work_mode(self) -> None:
        self.stop_custom2_csv(update_status=False)
        self.apply_targets(WORK_LEFT_POSE, WORK_RIGHT_POSE)
        self.set_status("work mode pose loaded into sliders")

    def set_drive_mode(self) -> None:
        self.stop_custom2_csv(update_status=False)
        self.apply_targets(DRIVE_LEFT_POSE, DRIVE_RIGHT_POSE)
        self.set_status("drive mode pose loaded into sliders")

    def set_custom1_mode(self) -> None:
        self.stop_custom2_csv(update_status=False)
        self.apply_targets(CUSTOM1_LEFT_POSE, CUSTOM1_RIGHT_POSE)
        self.set_status("custom mode 1 pose loaded into sliders")

    def toggle_custom2_csv(self) -> None:
        if self.csv_running:
            self.stop_custom2_csv()
            return

        try:
            self.csv_rows = load_csv_rows(
                Path(self.args.custom2_csv_path).expanduser(),
                self.args.joint_count,
            )
        except Exception as exc:
            self.set_status(f"custom mode 2 CSV error: {exc}")
            return

        if not self.csv_rows:
            self.set_status(f"custom mode 2 CSV empty: {self.args.custom2_csv_path}")
            return

        self.csv_index = 0
        self.csv_loop_count = 1
        self.csv_running = True
        self.custom2_button.setText("Stop CSV")
        self.worker.request_publish_enabled(True)
        self.start_next_custom2_csv_row()

    def start_next_custom2_csv_row(self) -> None:
        if not self.csv_running:
            return

        if self.csv_index >= len(self.csv_rows):
            self.csv_index = 0
            self.csv_loop_count += 1

        csv_duration, self.csv_target_left, self.csv_target_right = self.csv_rows[
            self.csv_index
        ]
        self.csv_duration = max(0.01, csv_duration / float(self.args.custom2_speed))
        self.csv_start_left, self.csv_start_right = self.current_targets()
        self.csv_start_t = time.monotonic()
        self.csv_timer.start(CSV_TIMER_MS)
        self.set_status(
            f"custom mode 2 CSV loop {self.csv_loop_count}, "
            f"row {self.csv_index + 1}/{len(self.csv_rows)} "
            f"({self.csv_duration:.2f}s, speed x{self.args.custom2_speed:.2f})"
        )
        self.step_custom2_csv()

    def step_custom2_csv(self) -> None:
        if not self.csv_running:
            return

        elapsed = time.monotonic() - self.csv_start_t
        t = max(0.0, min(1.0, elapsed / max(0.01, self.csv_duration)))
        alpha = smoothstep(t)
        left = [
            start + (target - start) * alpha
            for start, target in zip(self.csv_start_left, self.csv_target_left)
        ]
        right = [
            start + (target - start) * alpha
            for start, target in zip(self.csv_start_right, self.csv_target_right)
        ]
        self.apply_targets(left, right)

        if t >= 1.0:
            self.csv_timer.stop()
            self.csv_index += 1
            QtCore.QTimer.singleShot(0, self.start_next_custom2_csv_row)

    def set_all_zero(self) -> None:
        self.stop_custom2_csv(update_status=False)
        zeros = [0.0] * self.args.joint_count
        self.apply_targets(zeros, zeros)
        self.set_status("zero pose loaded into sliders")

    def shutdown(self) -> None:
        if self._closing:
            return
        self._closing = True
        self.stop_custom2_csv(update_status=False)
        self.worker.request_publish_enabled(False)
        self.worker.stop()
        self.worker.wait(3000)

    def closeEvent(self, event) -> None:
        self.shutdown()
        event.accept()


def validate_args(args: argparse.Namespace) -> None:
    if args.joint_count <= 0:
        raise ValueError("--joint-count must be positive")
    if args.publish_hz <= 0:
        raise ValueError("--publish-hz must be positive")
    if args.slider_range <= 0:
        raise ValueError("--slider-range must be positive")
    if args.custom2_speed <= 0:
        raise ValueError("--custom2-speed must be positive")


def main() -> int:
    args = parse_args()
    validate_args(args)

    app = QtWidgets.QApplication(sys.argv)
    window = SliderControlWindow(args)
    app.aboutToQuit.connect(window.shutdown)
    signal.signal(signal.SIGTERM, lambda _signum, _frame: app.quit())
    signal.signal(signal.SIGINT, lambda _signum, _frame: app.quit())
    window.show()
    return app.exec_()


if __name__ == "__main__":
    raise SystemExit(main())
