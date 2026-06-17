#!/usr/bin/env python3
from __future__ import annotations

import argparse
import time

from sub_master import (
    LEFT_IP,
    LEFT_LOCAL_PORT,
    LEFT_REMOTE_PORT,
    RIGHT_IP,
    RIGHT_LOCAL_PORT,
    RIGHT_REMOTE_PORT,
    load_kcan_sdk,
)


def parse_int(text: str) -> int:
    return int(text, 0)


def parse_nodes(selector: str) -> list[int]:
    if selector.lower() == "all":
        return list(range(1, 8))
    nodes: set[int] = set()
    for part in selector.split(","):
        part = part.strip()
        if not part:
            continue
        if "-" in part:
            start_s, end_s = part.split("-", 1)
            start = int(start_s)
            end = int(end_s)
            if start > end:
                start, end = end, start
            nodes.update(range(start, end + 1))
        else:
            nodes.add(int(part))
    result = sorted(nodes)
    if not result or any(node < 1 or node > 127 for node in result):
        raise argparse.ArgumentTypeError("node selector must be 1..127, range, list, or all")
    return result


def parse_key_values(items: list[str]) -> list[tuple[str, float]]:
    values: list[tuple[str, float]] = []
    for item in items:
        if "=" not in item:
            raise argparse.ArgumentTypeError(f"expected key=value, got: {item}")
        key, value_s = item.split("=", 1)
        if not key:
            raise argparse.ArgumentTypeError(f"empty key in: {item}")
        values.append((key, float(value_s)))
    return values


def board_defaults(arm: str) -> tuple[str, int, int]:
    if arm == "left":
        return LEFT_IP, LEFT_REMOTE_PORT, LEFT_LOCAL_PORT
    return RIGHT_IP, RIGHT_REMOTE_PORT, RIGHT_LOCAL_PORT


def write_raw(
    sdk,
    node: int,
    data_type: str,
    index: int,
    sub: int,
    value: float,
    timeout_ms: int,
) -> bool:
    if data_type == "u8":
        return bool(sdk.sdo_write_u8(node, index, sub, int(value), timeout_ms))
    if data_type == "u16":
        return bool(sdk.sdo_write_u16(node, index, sub, int(value), timeout_ms))
    if data_type == "u32":
        return bool(sdk.sdo_write_u32(node, index, sub, int(value), timeout_ms))
    if data_type == "f32":
        return bool(sdk.sdo_write_f32(node, index, sub, float(value), timeout_ms))
    raise ValueError("--raw TYPE must be one of u8/u16/u32/f32")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Write KCAN SDO/OD values using the same board ports as sub_master.py."
    )
    parser.add_argument("arm", choices=("left", "right"))
    parser.add_argument("nodes", help="node id, list, range, or all. examples: 6, 1-7, 1,3,7")
    parser.add_argument("values", nargs="*", help="OD writes as key=value")
    parser.add_argument("--ip", default=None)
    parser.add_argument("--remote-port", type=int, default=None)
    parser.add_argument("--local-port", type=int, default=None)
    parser.add_argument("--timeout-ms", type=int, default=300)
    parser.add_argument("--save-timeout-ms", type=int, default=500)
    parser.add_argument("--nmt-delay-ms", type=float, default=100.0)
    parser.add_argument("--save", action="store_true", help="call save_all_params after writes")
    parser.add_argument("--preop", action="store_true", help="send NMT pre-operational before writing")
    parser.add_argument(
        "--operational",
        action="store_true",
        help="send NMT operational before writing",
    )
    parser.add_argument(
        "--stop",
        action="store_true",
        help="send NMT stop after writes; can be used without OD writes",
    )
    parser.add_argument(
        "--reset",
        action="store_true",
        help="send NMT reset node after writes; can be used without OD writes",
    )
    parser.add_argument(
        "--raw",
        nargs=4,
        metavar=("TYPE", "INDEX", "SUB", "VALUE"),
        help="raw SDO write. TYPE is u8/u16/u32/f32. example: --raw f32 0x2900 0x04 30.0",
    )
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    nodes = parse_nodes(args.nodes)
    ip, remote_port, local_port = board_defaults(args.arm)
    ip = args.ip or ip
    remote_port = args.remote_port if args.remote_port is not None else remote_port
    local_port = args.local_port if args.local_port is not None else local_port

    raw_args = None
    key_values: list[tuple[str, float]] = []
    if args.raw:
        data_type, index_s, sub_s, value_s = args.raw
        raw_args = (data_type.lower(), parse_int(index_s), parse_int(sub_s), float(value_s))
        if raw_args[0] not in {"u8", "u16", "u32", "f32"}:
            raise ValueError("--raw TYPE must be one of u8/u16/u32/f32")
    else:
        key_values = parse_key_values(args.values)
        if not key_values and not (args.preop or args.operational or args.stop or args.reset):
            raise SystemExit(
                "No writes given. Use key=value, --raw, --preop, --operational, --stop, or --reset."
            )

    KcanSDK = load_kcan_sdk()
    sdk = KcanSDK(7)
    if not sdk.connect(ip, remote_port, local_port):
        raise RuntimeError(f"connect failed: {args.arm} {ip}:{remote_port}, local={local_port}")

    print(f"[CONNECT] {args.arm}: {ip}:{remote_port}, local={local_port}")
    ok_all = True
    try:
        for node in nodes:
            nmt_sent = False
            if args.preop:
                ok = bool(sdk.send_preoperational(node))
                ok_all = ok_all and ok
                nmt_sent = True
                text = "OK" if ok else "FAIL"
                print(f"[NMT] node {node} pre-operational  {text}")
            if args.operational:
                ok = bool(sdk.send_operational(node))
                ok_all = ok_all and ok
                nmt_sent = True
                text = "OK" if ok else "FAIL"
                print(f"[NMT] node {node} operational      {text}")
            if nmt_sent:
                time.sleep(args.nmt_delay_ms / 1000.0)
            print(f"\n========== NODE {node} ==========")

            if raw_args is not None:
                data_type, index, sub, value = raw_args
                ok = write_raw(sdk, node, data_type, index, sub, value, args.timeout_ms)
                ok_all = ok_all and ok
                text = "OK" if ok else f"FAIL abort=0x{sdk.last_sdo_abort_code():08x}"
                print(f"0x{index:04x}:{sub:02x} {data_type:<3} <- {value}  {text}")
            else:
                for key, value in key_values:
                    ok = bool(sdk.write_od_value_by_key(node, key, value, args.timeout_ms))
                    ok_all = ok_all and ok
                    text = "OK" if ok else f"FAIL abort=0x{sdk.last_sdo_abort_code():08x}"
                    print(f"{key:<32} <- {value}  {text}")

            if args.save:
                ok = bool(sdk.save_all_params(node, args.save_timeout_ms))
                ok_all = ok_all and ok
                text = "OK" if ok else f"FAIL abort=0x{sdk.last_sdo_abort_code():08x}"
                print(f"{'save_all_params':<32} {text}")

            if args.stop:
                ok = bool(sdk.send_stop(node))
                ok_all = ok_all and ok
                text = "OK" if ok else "FAIL"
                print(f"{'NMT stop':<32} {text}")

            if args.reset:
                ok = bool(sdk.reset_node(node))
                ok_all = ok_all and ok
                text = "OK" if ok else "FAIL"
                print(f"{'NMT reset node':<32} {text}")
    finally:
        sdk.disconnect()

    return 0 if ok_all else 2


if __name__ == "__main__":
    raise SystemExit(main())
