#!/usr/bin/env python3
from __future__ import annotations

import argparse
import ctypes
import html
import importlib.util
import os
import signal
import sys
import time
from dataclasses import dataclass
from pathlib import Path
from threading import Event


RUNNING = Event()
RUNNING.set()
JOINT_STATES_TOPIC = "rt/joint_states"

NODE_COUNT = 7
SOURCE_JOINT_COUNT = 7
POSITION_MODE = 3
SYNC_SEC = 0.020

LEFT_IP = "169.254.200.10"
RIGHT_IP = "169.254.200.11"

LEFT_REMOTE_PORT = 21000
LEFT_LOCAL_PORT = 21001

RIGHT_REMOTE_PORT = 22000
RIGHT_LOCAL_PORT = 22001


def find_sdk_root() -> Path:
    root = Path(__file__).resolve().parent
    candidates = (
        root / "kcan_sdk-develop-6.1.1",
        root.parent / "kcan_sdk-develop-6.1.1",
    )
    for candidate in candidates:
        if candidate.exists():
            return candidate
    raise RuntimeError("kcan_sdk-develop-6.1.1 not found near sub_master.py")


SDK_ROOT = find_sdk_root()
SDK_LIB = SDK_ROOT / "lib" / "libkalman_kcan.so"
SDK_PYTHON = SDK_ROOT / "python"


def on_sigint(_sig_num, _frame) -> None:
    RUNNING.clear()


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


@dataclass(frozen=True)
class BoardConfig:
    name: str
    ip: str
    remote_port: int
    local_port: int


@dataclass
class KcanCommandBoard:
    config: BoardConfig
    sdk: object
    active_nodes: list[int]
    connected: bool = False
    sync_started: bool = False

    def connect_and_start(
        self,
        node_count: int,
        init_retries: int,
        sdo_timeout_ms: int,
        strict_init: bool,
    ) -> None:
        if not self.sdk.connect(
            self.config.ip,
            self.config.remote_port,
            self.config.local_port,
        ):
            raise RuntimeError(
                f"{self.config.name} connect failed: "
                f"{self.config.ip}:{self.config.remote_port}, local={self.config.local_port}"
            )
        self.connected = True
        print(
            f"[CONNECT] {self.config.name}: "
            f"{self.config.ip}:{self.config.remote_port}, local={self.config.local_port}"
        )

        print(f"[NMT] {self.config.name} operational")
        if not self.sdk.send_operational(0x00):
            raise RuntimeError(f"{self.config.name} send_operational failed")
        time.sleep(0.05)

        for node_id in range(1, node_count + 1):
            mode_ok = False
            run_ok = False

            for attempt in range(1, init_retries + 1):
                print(
                    f"[MODE] {self.config.name} node {node_id} position mode "
                    f"({attempt}/{init_retries})"
                )
                mode_ok = bool(
                    self.sdk.set_control_mode(node_id, POSITION_MODE, sdo_timeout_ms)
                )
                if mode_ok:
                    break
                time.sleep(0.03)

            if not mode_ok:
                message = (
                    f"{self.config.name} node {node_id} set_control_mode failed, "
                    f"abort=0x{self.sdk.last_sdo_abort_code():08x}"
                )
                if strict_init:
                    raise RuntimeError(message)
                print(f"[WARN] {message}; skip node")
                continue

            for attempt in range(1, init_retries + 1):
                print(f"[RUN] {self.config.name} node {node_id} run=True ({attempt}/{init_retries})")
                run_ok = bool(self.sdk.set_run(node_id, True, sdo_timeout_ms))
                if run_ok:
                    break
                time.sleep(0.03)

            if not run_ok:
                message = (
                    f"{self.config.name} node {node_id} set_run failed, "
                    f"abort=0x{self.sdk.last_sdo_abort_code():08x}"
                )
                if strict_init:
                    raise RuntimeError(message)
                print(f"[WARN] {message}; skip node")
                continue

            self.active_nodes.append(node_id)
            time.sleep(0.01)

        self.sdk.start_sync(SYNC_SEC)
        self.sync_started = True

    def send_positions(self, values: list[float]) -> bool:
        targets = [
            (node_id, float(values[node_id - 1]))
            for node_id in self.active_nodes
            if node_id - 1 < len(values)
        ]
        if not targets:
            return True
        return bool(self.sdk.send_joint_command_sparse(targets))

    def feedback_positions(self, node_count: int) -> list[float | None]:
        positions, _velocities, _torques = self.sdk.get_joint_arrays()
        feedback: list[float | None] = []
        for node_id in range(1, node_count + 1):
            idx = node_id - 1
            if idx < len(positions) and bool(self.sdk.is_joint_updated(idx)):
                feedback.append(float(positions[idx]))
            else:
                feedback.append(None)
        return feedback

    def stop(self) -> None:
        try:
            if self.connected:
                nodes = self.active_nodes or list(range(1, NODE_COUNT + 1))
                for node_id in nodes:
                    print(f"[RUN] {self.config.name} node {node_id} run=False")
                    self.sdk.set_run(node_id, False)
                    time.sleep(0.005)

                print(f"[NMT] {self.config.name} stop")
                self.sdk.send_stop(0x00)
        finally:
            if self.sync_started:
                self.sdk.stop_sync()
            if self.connected:
                self.sdk.disconnect()


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Subscribe JointState and drive left/right KCAN actuators with 20 ms PDO."
    )
    parser.add_argument("--domain-id", type=int, default=0)
    parser.add_argument("--interface", type=str, default=None)
    parser.add_argument(
        "--peer",
        action="append",
        default=[],
        help="peer IP for CycloneDDS discovery; can be used multiple times",
    )
    parser.add_argument("--node-count", type=int, default=NODE_COUNT)
    parser.add_argument("--source-joint-count", type=int, default=SOURCE_JOINT_COUNT)
    parser.add_argument("--left-ip", default=LEFT_IP)
    parser.add_argument("--right-ip", default=RIGHT_IP)
    parser.add_argument("--left-remote-port", type=int, default=LEFT_REMOTE_PORT)
    parser.add_argument("--left-local-port", type=int, default=LEFT_LOCAL_PORT)
    parser.add_argument("--right-remote-port", type=int, default=RIGHT_REMOTE_PORT)
    parser.add_argument("--right-local-port", type=int, default=RIGHT_LOCAL_PORT)
    parser.add_argument("--init-retries", type=int, default=3)
    parser.add_argument("--sdo-timeout-ms", type=int, default=700)
    parser.add_argument(
        "--strict-init",
        action="store_true",
        help="abort if any node fails mode/run init",
    )
    return parser.parse_args()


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


def extract_arm_positions(message, arm: str, node_count: int, source_joint_count: int) -> list[float] | None:
    names = list(message.name)
    positions = list(message.position)

    if names:
        values: list[float] = []
        for node_id in range(1, node_count + 1):
            key = f"{arm}_joint{node_id}"
            try:
                idx = names.index(key)
            except ValueError:
                return None
            if idx >= len(positions):
                return None
            values.append(float(positions[idx]))
        return values

    offset = 0 if arm == "left" else source_joint_count
    if len(positions) < offset + node_count:
        return None
    return [float(v) for v in positions[offset : offset + node_count]]


def render_status(
    count: int,
    left: list[float] | None,
    right: list[float] | None,
    left_feedback: list[float | None] | None,
    right_feedback: list[float | None] | None,
    node_count: int,
) -> str:
    def fmt(values: list[float] | list[float | None] | None, idx: int) -> str:
        if values is None or idx >= len(values) or values[idx] is None:
            return "--".rjust(9)
        return f"{float(values[idx]):+9.5f}"

    lines = [
        "=== KCAN DDS -> PDO bridge ===",
        f"time={time.strftime('%H:%M:%S')}  recv={count}  pdo_period=20ms  topic={JOINT_STATES_TOPIC}",
        "Ctrl+C -> run false + NMT stop",
        "",
        "node   left_cmd    left_fb  right_cmd   right_fb",
        "----  ---------  ---------  ---------  ---------",
    ]
    for idx in range(node_count):
        lines.append(
            f"{idx + 1:>4}  "
            f"{fmt(left, idx)}  "
            f"{fmt(left_feedback, idx)}  "
            f"{fmt(right, idx)}  "
            f"{fmt(right_feedback, idx)}"
        )
    return "\n".join(lines)


def main() -> int:
    args = parse_args()
    if args.node_count <= 0:
        raise ValueError("--node-count must be positive")
    if args.source_joint_count < args.node_count:
        raise ValueError("--source-joint-count must be >= --node-count")
    if args.init_retries <= 0:
        raise ValueError("--init-retries must be positive")

    apply_cyclonedds_options(args.interface, args.peer)
    signal.signal(signal.SIGINT, on_sigint)
    signal.signal(signal.SIGTERM, on_sigint)

    from cyclonedds.domain import DomainParticipant
    from cyclonedds.sub import DataReader
    from cyclonedds.topic import Topic
    from dds_types import JointState_, Topics

    KcanSDK = load_kcan_sdk()

    participant = DomainParticipant(domain_id=args.domain_id)
    topic_joint_state = Topic(participant, Topics.JOINT_STATES, JointState_)
    reader_joint_state = DataReader(participant, topic_joint_state)

    left_board = KcanCommandBoard(
        BoardConfig("left", args.left_ip, args.left_remote_port, args.left_local_port),
        KcanSDK(args.source_joint_count),
        [],
    )
    right_board = KcanCommandBoard(
        BoardConfig("right", args.right_ip, args.right_remote_port, args.right_local_port),
        KcanSDK(args.source_joint_count),
        [],
    )
    boards = [left_board, right_board]

    count = 0
    latest_left: list[float] | None = None
    latest_right: list[float] | None = None
    latest_left_feedback: list[float | None] | None = None
    latest_right_feedback: list[float | None] | None = None
    next_pdo_t = time.monotonic()

    try:
        for board in boards:
            board.connect_and_start(
                args.node_count,
                args.init_retries,
                args.sdo_timeout_ms,
                args.strict_init,
            )
            print(f"[ACTIVE] {board.config.name}: nodes={board.active_nodes or 'none'}")
        print("[SYNC] 20.0 ms")
        print("[WAIT] waiting for JointState...")
        print("\033[2J", end="")

        while RUNNING.is_set():
            for message in reader_joint_state.take(N=32):
                count += 1
                left = extract_arm_positions(
                    message, "left", args.node_count, args.source_joint_count
                )
                right = extract_arm_positions(
                    message, "right", args.node_count, args.source_joint_count
                )
                if left is not None:
                    latest_left = left
                if right is not None:
                    latest_right = right

            now = time.monotonic()
            if now >= next_pdo_t:
                if latest_left is not None and not left_board.send_positions(latest_left):
                    print("\n[WARN] left PDO send failed")
                if latest_right is not None and not right_board.send_positions(latest_right):
                    print("\n[WARN] right PDO send failed")
                latest_left_feedback = left_board.feedback_positions(args.node_count)
                latest_right_feedback = right_board.feedback_positions(args.node_count)
                next_pdo_t += SYNC_SEC
                if next_pdo_t < now:
                    next_pdo_t = now + SYNC_SEC

            print(
                "\033[H"
                + render_status(
                    count,
                    latest_left,
                    latest_right,
                    latest_left_feedback,
                    latest_right_feedback,
                    args.node_count,
                ),
                end="",
            )
            print("\033[J", end="")
            sys.stdout.flush()
            time.sleep(0.001)

    finally:
        print("\n[STOP] shutdown sequence")
        for board in boards:
            try:
                board.stop()
            except Exception as exc:
                print(f"[WARN] {board.config.name} stop failed: {exc}")
        print("[DONE]")

    return 0


if __name__ == "__main__":
    raise SystemExit(main())
