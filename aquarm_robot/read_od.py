#!/usr/bin/env python3
from __future__ import annotations

import argparse
import re
import time

from sub_master import (
    LEFT_IP,
    LEFT_LOCAL_PORT,
    LEFT_REMOTE_PORT,
    RIGHT_IP,
    RIGHT_LOCAL_PORT,
    RIGHT_REMOTE_PORT,
    SDK_ROOT,
    load_kcan_sdk,
)


OD_INC = SDK_ROOT / "include" / "builtin_od.inc"
OD_RE = re.compile(
    r'^\{"(?P<key>[^"]+)",\s*'
    r'(?P<index>0x[0-9a-fA-F]+),\s*'
    r'(?P<sub>0x[0-9a-fA-F]+),\s*'
    r'KcanSDK::OdType::(?P<type>[A-Z0-9]+),\s*'
    r'"(?P<label>[^"]*)",\s*'
    r'(?P<save>true|false),\s*'
    r'"(?P<access>[^"]+)"'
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


def load_od_entries() -> list[dict[str, object]]:
    entries: list[dict[str, object]] = []
    if not OD_INC.exists():
        return entries
    for line in OD_INC.read_text(encoding="utf-8").splitlines():
        match = OD_RE.match(line.strip())
        if not match:
            continue
        item = match.groupdict()
        entries.append(
            {
                "key": item["key"],
                "index": int(item["index"], 16),
                "sub": int(item["sub"], 16),
                "type": item["type"].lower(),
                "label": item["label"],
                "access": item["access"],
            }
        )
    return entries


def board_defaults(arm: str) -> tuple[str, int, int]:
    if arm == "left":
        return LEFT_IP, LEFT_REMOTE_PORT, LEFT_LOCAL_PORT
    return RIGHT_IP, RIGHT_REMOTE_PORT, RIGHT_LOCAL_PORT


def read_raw(sdk, node: int, data_type: str, index: int, sub: int, timeout_ms: int):
    fn = {
        "u8": sdk.sdo_read_u8,
        "u16": sdk.sdo_read_u16,
        "u32": sdk.sdo_read_u32,
        "f32": sdk.sdo_read_f32,
    }[data_type]
    return fn(node, index, sub, timeout_ms)


def read_key_with_retries(sdk, node: int, key: str, timeout_ms: int, retries: int, retry_delay_ms: float):
    attempts = max(1, retries + 1)
    for attempt in range(1, attempts + 1):
        ok, value = sdk.read_od_value_by_key(node, key, timeout_ms)
        if ok or attempt >= attempts:
            return ok, value, attempt
        time.sleep(retry_delay_ms / 1000.0)
    return False, 0.0, attempts


def read_raw_with_retries(
    sdk,
    node: int,
    data_type: str,
    index: int,
    sub: int,
    timeout_ms: int,
    retries: int,
    retry_delay_ms: float,
):
    attempts = max(1, retries + 1)
    for attempt in range(1, attempts + 1):
        ok, value = read_raw(sdk, node, data_type, index, sub, timeout_ms)
        if ok or attempt >= attempts:
            return ok, value, attempt
        time.sleep(retry_delay_ms / 1000.0)
    return False, 0.0, attempts


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Read KCAN SDO/OD values using the same board ports as sub_master.py."
    )
    parser.add_argument("arm", nargs="?", choices=("left", "right"))
    parser.add_argument(
        "nodes",
        nargs="?",
        help="node id, list, range, or all. examples: 6, 1-7, 1,3,7",
    )
    parser.add_argument("keys", nargs="*", help="OD keys to read. Use --all for every known key.")
    parser.add_argument("--all", action="store_true", help="read every known builtin OD key")
    parser.add_argument("--list-keys", action="store_true", help="print known OD keys and exit")
    parser.add_argument("--ip", default=None)
    parser.add_argument("--remote-port", type=int, default=None)
    parser.add_argument("--local-port", type=int, default=None)
    parser.add_argument("--timeout-ms", type=int, default=300)
    parser.add_argument("--retries", type=int, default=2, help="retry count per OD item")
    parser.add_argument("--retry-delay-ms", type=float, default=30.0)
    parser.add_argument("--nmt-delay-ms", type=float, default=100.0)
    parser.add_argument("--preop", action="store_true", help="send NMT pre-operational before reading")
    parser.add_argument(
        "--operational",
        action="store_true",
        help="send NMT operational before reading",
    )
    parser.add_argument(
        "--include-write-only",
        action="store_true",
        help="include write-only OD keys when --all is used",
    )
    parser.add_argument(
        "--max-consecutive-fails",
        type=int,
        default=8,
        help="stop a node after this many consecutive failures; 0 disables",
    )
    parser.add_argument(
        "--raw",
        nargs=3,
        metavar=("TYPE", "INDEX", "SUB"),
        help="raw SDO read. TYPE is u8/u16/u32/f32, INDEX/SUB accept hex. example: --raw f32 0x2510 0x03",
    )
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    entries = load_od_entries()

    if args.list_keys:
        for entry in entries:
            print(
                f"{entry['key']:<32} 0x{entry['index']:04x}:{entry['sub']:02x} "
                f"{entry['type']:<4} {entry['access']:<2} {entry['label']}"
            )
        return 0

    if args.arm is None or args.nodes is None:
        raise SystemExit("arm and nodes are required unless --list-keys is used")
    if args.retries < 0:
        raise ValueError("--retries must be >= 0")

    nodes = parse_nodes(args.nodes)
    ip, remote_port, local_port = board_defaults(args.arm)
    ip = args.ip or ip
    remote_port = args.remote_port if args.remote_port is not None else remote_port
    local_port = args.local_port if args.local_port is not None else local_port

    if args.raw:
        data_type, index_s, sub_s = args.raw
        data_type = data_type.lower()
        if data_type not in {"u8", "u16", "u32", "f32"}:
            raise ValueError("--raw TYPE must be one of u8/u16/u32/f32")
        keys: list[str] = []
        index = parse_int(index_s)
        sub = parse_int(sub_s)
    else:
        if args.all:
            keys = [
                str(entry["key"])
                for entry in entries
                if args.include_write_only or "r" in str(entry["access"])
            ]
        else:
            keys = args.keys
        if not keys:
            raise SystemExit("No keys given. Use keys, --all, --raw, or --list-keys.")
        index = 0
        sub = 0
        data_type = ""

    KcanSDK = load_kcan_sdk()
    sdk = KcanSDK(7)
    if not sdk.connect(ip, remote_port, local_port):
        raise RuntimeError(f"connect failed: {args.arm} {ip}:{remote_port}, local={local_port}")

    print(f"[CONNECT] {args.arm}: {ip}:{remote_port}, local={local_port}")
    ok_all = True
    try:
        for node in nodes:
            if args.preop:
                sdk.send_preoperational(node)
            if args.operational:
                sdk.send_operational(node)
            if args.preop or args.operational:
                time.sleep(args.nmt_delay_ms / 1000.0)
            print(f"\n========== NODE {node} ==========")
            if args.raw:
                ok, value, attempt = read_raw_with_retries(
                    sdk,
                    node,
                    data_type,
                    index,
                    sub,
                    args.timeout_ms,
                    args.retries,
                    args.retry_delay_ms,
                )
                ok_all = ok_all and bool(ok)
                text = value if ok else f"FAIL abort=0x{sdk.last_sdo_abort_code():08x}"
                suffix = "" if attempt == 1 else f"  attempts={attempt}"
                print(f"0x{index:04x}:{sub:02x} {data_type:<3} = {text}{suffix}")
                continue

            consecutive_fails = 0
            for key in keys:
                ok, value, attempt = read_key_with_retries(
                    sdk,
                    node,
                    key,
                    args.timeout_ms,
                    args.retries,
                    args.retry_delay_ms,
                )
                ok_all = ok_all and bool(ok)
                if ok:
                    consecutive_fails = 0
                else:
                    consecutive_fails += 1
                text = f"{value:.6f}" if ok else f"FAIL abort=0x{sdk.last_sdo_abort_code():08x}"
                suffix = "" if attempt == 1 else f"  attempts={attempt}"
                print(f"{key:<32} = {text}{suffix}")
                if (
                    args.max_consecutive_fails > 0
                    and consecutive_fails >= args.max_consecutive_fails
                ):
                    print(
                        f"[STOP] {consecutive_fails} consecutive failures. "
                        "Check IP/port/node/power or lower --timeout-ms."
                    )
                    break
    finally:
        sdk.disconnect()

    return 0 if ok_all else 2


if __name__ == "__main__":
    raise SystemExit(main())
