#!/usr/bin/env python3
"""Flash ESP32 firmware over high-latency RFC2217 serial links (e.g. Tailscale DERP).

Reads offsets, flash arguments, and binary paths from <build-dir>/flasher_args.json
and raises esptool's default sync/command timeouts before invoking esptool.main().
Run inside an activated ESP-IDF shell (`source <esp-idf>/export.sh`).
"""

from __future__ import annotations

import argparse
import json
from pathlib import Path
import sys
from typing import List, Optional
from urllib.parse import urlsplit


def parse_args(argv: Optional[List[str]] = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(
        description="Flash ESP32 images via esptool with configurable RFC2217 timeouts."
    )
    parser.add_argument(
        "--port",
        "-p",
        required=True,
        help="Serial device or RFC2217 URL, e.g. rfc2217://host:4000?ign_set_control",
    )
    parser.add_argument(
        "--build-dir",
        "-B",
        default="build-v4-pid",
        help="ESP-IDF build directory containing flasher_args.json (default: build-v4-pid)",
    )
    parser.add_argument(
        "--baud",
        "-b",
        type=int,
        default=115200,
        help="UART flash baudrate (default: 115200)",
    )
    parser.add_argument(
        "--app-only",
        action="store_true",
        help="Flash only the app image from flasher_args.json instead of bootloader+table+app",
    )
    parser.add_argument("--sync-timeout", type=float, default=1.5)
    parser.add_argument("--mem-end-timeout", type=float, default=2.0)
    parser.add_argument("--default-timeout", type=float, default=6.0)
    parser.add_argument("--reset-delay", type=float, default=0.2)
    parser.add_argument(
        "--network-timeout",
        type=float,
        default=12.0,
        help="RFC2217 negotiation timeout appended as timeout=<sec> when absent (default: 12.0)",
    )
    return parser.parse_args(argv)


def normalize_port_url(port: str, network_timeout: float) -> str:
    if not port.lower().startswith("rfc2217://"):
        return port
    query = urlsplit(port).query
    has_timeout = any(part.split("=", 1)[0] == "timeout" for part in query.split("&") if part)
    if has_timeout:
        return port
    sep = "&" if "?" in port else "?"
    return f"{port}{sep}timeout={network_timeout:g}"


def build_esptool_cmd(args: argparse.Namespace, build_dir: Path) -> List[str]:
    manifest_path = build_dir / "flasher_args.json"
    if not manifest_path.is_file():
        raise FileNotFoundError(f"Missing flasher manifest: {manifest_path}")

    manifest = json.loads(manifest_path.read_text(encoding="utf-8"))
    extra = manifest.get("extra_esptool_args", {})
    port = normalize_port_url(args.port, args.network_timeout)

    cmd: List[str] = [
        "--chip",
        str(extra.get("chip", "esp32")),
        "--port",
        port,
        "--baud",
        str(args.baud),
        "--before",
        str(extra.get("before", "default_reset")),
        "--after",
        str(extra.get("after", "hard_reset")),
    ]
    if not extra.get("stub", True):
        cmd.append("--no-stub")

    cmd.append("write_flash")
    cmd.extend(str(item) for item in manifest.get("write_flash_args", []))

    if args.app_only:
        app_entry = manifest["app"]
        app_path = build_dir / app_entry["file"]
        if not app_path.is_file():
            raise FileNotFoundError(f"Missing app binary: {app_path}")
        cmd.extend([str(app_entry["offset"]), str(app_path)])
    else:
        flash_files = manifest["flash_files"]
        for offset, rel_path in sorted(flash_files.items(), key=lambda kv: int(kv[0], 0)):
            bin_path = build_dir / rel_path
            if not bin_path.is_file():
                raise FileNotFoundError(f"Missing flash binary: {bin_path}")
            cmd.extend([str(offset), str(bin_path)])

    return cmd


def main(argv: Optional[List[str]] = None) -> int:
    args = parse_args(argv)
    build_dir = Path(args.build_dir)
    cmd = build_esptool_cmd(args, build_dir)

    try:
        import esptool
        import esptool.loader
        import esptool.reset
    except ImportError:
        print(
            "Error: esptool is not available in the current Python environment. "
            "Activate ESP-IDF first (`source <esp-idf>/export.sh`).",
            file=sys.stderr,
        )
        return 2

    esptool.loader.SYNC_TIMEOUT = args.sync_timeout
    esptool.loader.MEM_END_ROM_TIMEOUT = args.mem_end_timeout
    esptool.loader.DEFAULT_TIMEOUT = args.default_timeout
    esptool.reset.DEFAULT_RESET_DELAY = args.reset_delay

    orig_command = esptool.loader.ESPLoader.command

    def _command_with_min_timeout(
        self, op=None, data=b"", chk=0, wait_response=True, timeout=args.default_timeout
    ):
        if op == self.ESP_SYNC:
            floor = args.sync_timeout
        elif op == self.ESP_MEM_END:
            floor = args.mem_end_timeout
        else:
            floor = args.default_timeout
        effective = max(float(timeout), float(floor))
        return orig_command(
            self,
            op=op,
            data=data,
            chk=chk,
            wait_response=wait_response,
            timeout=effective,
        )

    esptool.loader.ESPLoader.command = _command_with_min_timeout

    print("Running esptool:", " ".join(cmd))
    esptool.main(cmd)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
