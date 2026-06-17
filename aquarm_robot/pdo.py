#!/usr/bin/env python3
from __future__ import annotations

import argparse
import signal
import time
from threading import Event

from sub_master import (
    LEFT_IP,
    LEFT_LOCAL_PORT,
    LEFT_REMOTE_PORT,
    NODE_COUNT,
    POSITION_MODE,
    RIGHT_IP,
    RIGHT_LOCAL_PORT,
    RIGHT_REMOTE_PORT,
    SYNC_SEC,
    load_kcan_sdk,
)


RUNNING = Event()
RUNNING.set()


def on_signal(_signum, _frame) -> None:
    RUNNING.clear()


def parse_node(text: str) -> int:
    node_id = int(text, 0)
    if not 1 <= node_id <= 127:
        raise argparse.ArgumentTypeError("node id must be 1..127")
    return node_id


def board_defaults(arm: str) -> tuple[str, int, int]:
    if arm == "left":
        return LEFT_IP, LEFT_REMOTE_PORT, LEFT_LOCAL_PORT
    return RIGHT_IP, RIGHT_REMOTE_PORT, RIGHT_LOCAL_PORT


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Send a KCAN PDO position command to one left/right node."
    )
    parser.add_argument("arm", choices=("left", "right"), help="target arm board")
    parser.add_argument("node", type=parse_node, help="target node id, e.g. 6")
    parser.add_argument("target", type=float, help="position target in rad")
    parser.add_argument("--ip", default=None)
    parser.add_argument("--remote-port", type=int, default=None)
    parser.add_argument("--local-port", type=int, default=None)
    parser.add_argument("--joint-count", type=int, default=NODE_COUNT)
    parser.add_argument("--mode", type=int, default=POSITION_MODE)
    parser.add_argument("--sync-sec", type=float, default=SYNC_SEC)
    parser.add_argument("--sdo-timeout-ms", type=int, default=700)
    parser.add_argument("--init-delay-ms", type=float, default=50.0)
    parser.add_argument(
        "--no-init",
        action="store_true",
        help="skip NMT operational, position mode, and run=True setup",
    )
    parser.add_argument(
        "--duration",
        type=float,
        default=None,
        help="repeat for this many seconds; omitted sends once and waits",
    )
    parser.add_argument(
        "--hz",
        type=float,
        default=50.0,
        help="PDO repeat rate when --duration is greater than 0",
    )
    parser.add_argument(
        "--keep-run",
        action="store_true",
        help="do not set run=False or NMT stop on exit",
    )
    parser.add_argument(
        "--once",
        action="store_true",
        help="send one PDO command and exit immediately",
    )
    parser.add_argument(
        "--feedback-timeout",
        type=float,
        default=1.0,
        help="seconds to wait for current positions before holding non-target nodes",
    )
    parser.add_argument(
        "--unsafe-sparse",
        action="store_true",
        help="send SDK sparse payload directly; non-target slots are zero-filled",
    )
    return parser.parse_args()


def print_feedback(sdk, node_id: int, target: float) -> None:
    idx = node_id - 1
    positions, _velocities, _torques = sdk.get_joint_arrays()
    if idx < len(positions):
        print(
            f"\rnode={node_id} target={target:+.6f} pos={float(positions[idx]):+.6f}",
            end="",
            flush=True,
        )


def send_pdo(sdk, node_id: int, target: float) -> bool:
    return bool(sdk.send_joint_command_sparse([(node_id, float(target))]))


def read_positions(sdk, joint_count: int) -> list[float]:
    positions, _velocities, _torques = sdk.get_joint_arrays()
    return [float(positions[idx]) if idx < len(positions) else 0.0 for idx in range(joint_count)]


def wait_current_positions(sdk, joint_count: int, timeout_sec: float) -> list[float]:
    deadline = time.monotonic() + timeout_sec
    while RUNNING.is_set() and time.monotonic() < deadline:
        if all(bool(sdk.is_joint_updated(idx)) for idx in range(joint_count)):
            return read_positions(sdk, joint_count)
        time.sleep(0.002)
    missing = [
        str(idx + 1)
        for idx in range(joint_count)
        if not bool(sdk.is_joint_updated(idx))
    ]
    raise RuntimeError(
        "current position feedback missing for node(s): "
        f"{', '.join(missing)}. Use --unsafe-sparse only if zero-filled slots are acceptable."
    )


def make_hold_command(current_positions: list[float], node_id: int, target: float) -> list[float]:
    command = list(current_positions)
    command[node_id - 1] = float(target)
    return command


def send_target_command(sdk, node_id: int, target: float, hold_command: list[float] | None) -> bool:
    if hold_command is None:
        return send_pdo(sdk, node_id, target)
    hold_command[node_id - 1] = float(target)
    return bool(sdk.send_joint_command(hold_command))


def main() -> int:
    args = parse_args()
    if args.joint_count <= 0:
        raise ValueError("--joint-count must be positive")
    if args.node > args.joint_count:
        raise ValueError("--joint-count must be >= node")
    if args.sync_sec <= 0:
        raise ValueError("--sync-sec must be positive")
    if args.hz <= 0:
        raise ValueError("--hz must be positive")
    if args.duration is not None and args.duration < 0:
        raise ValueError("--duration must be >= 0")
    if args.feedback_timeout < 0:
        raise ValueError("--feedback-timeout must be >= 0")

    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)

    ip, remote_port, local_port = board_defaults(args.arm)
    ip = args.ip or ip
    remote_port = args.remote_port if args.remote_port is not None else remote_port
    local_port = args.local_port if args.local_port is not None else local_port

    KcanSDK = load_kcan_sdk()
    sdk = KcanSDK(args.joint_count)
    connected = False
    sync_started = False
    run_enabled = False
    ok_all = True

    try:
        if not sdk.connect(ip, remote_port, local_port):
            raise RuntimeError(f"connect failed: {args.arm} {ip}:{remote_port}, local={local_port}")
        connected = True
        print(f"[CONNECT] {args.arm}: {ip}:{remote_port}, local={local_port}")

        if not args.no_init:
            print(f"[NMT] node {args.node} operational")
            if not sdk.send_operational(args.node):
                raise RuntimeError(f"send_operational({args.node}) failed")
            time.sleep(args.init_delay_ms / 1000.0)

            print(f"[MODE] node {args.node} position mode ({args.mode})")
            if not sdk.set_control_mode(args.node, args.mode, args.sdo_timeout_ms):
                raise RuntimeError(
                    f"set_control_mode({args.node}, {args.mode}) failed, "
                    f"abort=0x{sdk.last_sdo_abort_code():08x}"
                )
            time.sleep(args.init_delay_ms / 1000.0)

            print(f"[RUN] node {args.node} run=True")
            if not sdk.set_run(args.node, True, args.sdo_timeout_ms):
                raise RuntimeError(
                    f"set_run({args.node}, True) failed, "
                    f"abort=0x{sdk.last_sdo_abort_code():08x}"
                )
            run_enabled = True
            time.sleep(args.init_delay_ms / 1000.0)

        sdk.start_sync(args.sync_sec)
        sync_started = True
        print(f"[SYNC] {args.sync_sec * 1000.0:.1f} ms")

        hold_command = None
        if args.unsafe_sparse:
            print("[WARN] unsafe sparse mode: non-target PDO slots are zero-filled")
        else:
            current_positions = wait_current_positions(
                sdk,
                args.joint_count,
                args.feedback_timeout,
            )
            hold_command = make_hold_command(current_positions, args.node, args.target)
            print("[HOLD] non-target nodes use current feedback positions")

        print(f"[PDO] send once: node={args.node}, target={args.target:+.6f} rad")
        ok_all = send_target_command(sdk, args.node, args.target, hold_command)
        text = "OK" if ok_all else "FAIL"
        print(f"[PDO] {text}")

        if args.once:
            return 0 if ok_all else 2

        if args.duration is None:
            print("[WAIT] command sent once. Ctrl+C -> stop")
            while RUNNING.is_set():
                print_feedback(sdk, args.node, args.target)
                time.sleep(0.1)
            print()
            return 0 if ok_all else 2

        period_sec = 1.0 / args.hz
        deadline = time.monotonic() + args.duration
        next_tick = time.monotonic()
        seq = 0
        print(
            f"[PDO] repeat: node={args.node}, target={args.target:+.6f} rad, "
            f"duration={args.duration:.3f}s, hz={args.hz:.1f}"
        )
        while RUNNING.is_set() and time.monotonic() < deadline:
            if not send_target_command(sdk, args.node, args.target, hold_command):
                ok_all = False
                print(f"\n[WARN] send_joint_command_sparse({args.node}) failed")

            if seq % max(1, int(args.hz / 5.0)) == 0:
                print_feedback(sdk, args.node, args.target)

            seq += 1
            next_tick += period_sec
            sleep_sec = next_tick - time.monotonic()
            if sleep_sec > 0:
                time.sleep(sleep_sec)
            else:
                next_tick = time.monotonic()
        print()
    finally:
        try:
            if connected and run_enabled and not args.keep_run:
                print(f"[RUN] node {args.node} run=False")
                sdk.set_run(args.node, False, args.sdo_timeout_ms)
                time.sleep(0.02)

                print(f"[NMT] node {args.node} stop")
                sdk.send_stop(args.node)
        finally:
            if sync_started:
                sdk.stop_sync()
            if connected:
                sdk.disconnect()
            print("[DONE]")

    return 0 if ok_all else 2


if __name__ == "__main__":
    raise SystemExit(main())
