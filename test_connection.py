#!/usr/bin/env python3
"""Phase 1 CLI test & protocol debugger for app.uscc.mn:63002.

Examples:
    # Default: send 05/13 for route 11100020 (Ч:2) and print HEX + decoded strings/stations
    python3 test_connection.py

    # Query a specific route in English
    python3 test_connection.py --route-id 11100070 --lang 1

    # Send a raw custom command/body (hex) to inspect unknown live-bus opcodes
    python3 test_connection.py --cmd 05/15 --body-hex "3464a90000"
"""

from __future__ import annotations

import argparse
import logging
import sys

from client import DEFAULT_HOST, DEFAULT_PORT, UBSmartBusClient
from protocol import (
    LANG_MONGOLIAN,
    ProtocolError,
    decode_route_stations_body,
    format_hex_dump,
)


def configure_logging(verbose: bool) -> None:
    logging.basicConfig(
        level=logging.DEBUG if verbose else logging.INFO,
        format="%(asctime)s [%(levelname)s] %(name)s: %(message)s",
        datefmt="%H:%M:%S",
    )


def main() -> int:
    parser = argparse.ArgumentParser(
        description="Test live binary TCP connectivity to UB Smart Bus (app.uscc.mn:63002)."
    )
    parser.add_argument("--host", default=DEFAULT_HOST, help="TCP server host")
    parser.add_argument("--port", type=int, default=DEFAULT_PORT, help="TCP server port")
    parser.add_argument("--timeout", type=float, default=10.0, help="Socket timeout in seconds")
    parser.add_argument(
        "--route-id",
        type=int,
        default=11100020,
        help="Route ID for 05/13 station query (default: 11100020 = Ч:2)",
    )
    parser.add_argument(
        "--start",
        type=int,
        default=1,
        help="1-based start offset for 05/13 pagination (default: 1)",
    )
    parser.add_argument(
        "--lang",
        type=int,
        choices=(0, 1),
        default=LANG_MONGOLIAN,
        help="Language flag: 0=Mongolian, 1=English",
    )
    parser.add_argument(
        "--cmd",
        default=None,
        help="Optional custom command as MAJ/MIN in hex (e.g. 05/15) instead of 05/13",
    )
    parser.add_argument(
        "--body-hex",
        default="",
        help="Hex-encoded body bytes for --cmd (spaces ignored)",
    )
    parser.add_argument("-v", "--verbose", action="store_true", help="Verbose logging")
    args = parser.parse_args()

    configure_logging(args.verbose)

    try:
        with UBSmartBusClient(
            host=args.host,
            port=args.port,
            timeout=args.timeout,
            hex_logging=True,
        ) as client:
            if args.cmd:
                major_s, minor_s = args.cmd.split("/")
                cmd_major = int(major_s, 16)
                cmd_minor = int(minor_s, 16)
                body = bytes.fromhex(args.body_hex.replace(" ", ""))
                print(f"\n=== Sending custom command {cmd_major:02x}/{cmd_minor:02x} ===")
                exchange = client.request(cmd_major, cmd_minor, body, retries=0)
                print(f"\nResponse cmd: {exchange.parsed['cmd_hex']} ({exchange.latency_ms:.1f} ms)")
                print(
                    f"CRC: received=0x{exchange.parsed['crc_received']:04x}, "
                    f"computed=0x{exchange.parsed['crc_computed']:04x} "
                    f"({exchange.parsed['crc_status']})"
                )
                print("\n--- Response Body HEX ---")
                print(format_hex_dump(exchange.parsed["body"]))
                print("\n--- Extracted UTF-8 Strings ---")
                print(exchange.strings["utf8"] or "(none)")
                print("\n--- Extracted UTF-16LE Strings ---")
                print(exchange.strings["utf16le"] or "(none)")
                return 0

            print(
                f"\n=== Sending 05/13 (Route Stations) for route_id={args.route_id}, "
                f"start={args.start}, lang={args.lang} ==="
            )
            decoded, exchange = client.get_route_stations(
                args.route_id, start=args.start, language=args.lang
            )

            print(f"\nResponse cmd: {exchange.parsed['cmd_hex']} ({exchange.latency_ms:.1f} ms)")
            print(
                f"Header: seq={exchange.parsed['sequence']}, ver={exchange.parsed['version']}, "
                f"body_len={exchange.parsed['body_length']}"
            )
            print(
                f"CRC16/MODBUS: received=0x{exchange.parsed['crc_received']:04x}, "
                f"computed=0x{exchange.parsed['crc_computed']:04x} "
                f"({exchange.parsed['crc_status']})"
            )

            print("\n--- Extracted UTF-8 Strings (mobile codes / ASCII) ---")
            for s in exchange.strings["utf8"]:
                print(f"  {s}")

            print("\n--- Extracted UTF-16LE Strings (station names) ---")
            for s in exchange.strings["utf16le"]:
                print(f"  {s}")

            print(
                f"\n--- Decoded 05/14 Stations "
                f"(page {decoded['page_count']} of total {decoded['total_stations']}) ---"
            )
            for idx, st in enumerate(decoded["stations"], start=args.start):
                print(
                    f"  #{idx:02d}  id={st['station_id']:<10} code={st['mobile_code']:<6} "
                    f"lat={st['latitude']:.6f} lon={st['longitude']:.6f}  {st['name']}"
                )

            return 0
    except (OSError, ConnectionError, ProtocolError) as exc:
        print(f"\n[ERROR] {type(exc).__name__}: {exc}", file=sys.stderr)
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
