"""Central configuration for the UB Smart Bus Tracker.

Verified live vehicle-position command on `app.uscc.mn:63002`:
    Request:  version=0x04, cmd=05/17, body=<iB (route_id, 0x01)
    Response: version=0x04, cmd=05/18, body=u8(count) + count * [u16(stop_seq), u8(flag), 8B bus_no]
"""

from __future__ import annotations

import os


def _parse_hex_byte(env_name: str, default: int) -> int:
    raw = os.getenv(env_name)
    if not raw:
        return default
    return int(raw.strip(), 16) & 0xFF


def _parse_cmd_pair(default_major: int, default_minor: int) -> tuple[int, int]:
    """Allow either UB_BUS_CMD='05/17' or UB_BUS_CMD_MAJOR + UB_BUS_CMD_MINOR."""
    combined = os.getenv("UB_BUS_CMD")
    if combined and "/" in combined:
        maj_s, min_s = combined.strip().split("/", 1)
        return int(maj_s, 16) & 0xFF, int(min_s, 16) & 0xFF
    return (
        _parse_hex_byte("UB_BUS_CMD_MAJOR", default_major),
        _parse_hex_byte("UB_BUS_CMD_MINOR", default_minor),
    )


# TCP Server endpoint
TCP_HOST: str = os.getenv("UB_TCP_HOST", "app.uscc.mn")
TCP_PORT: int = int(os.getenv("UB_TCP_PORT", "63002"))
TCP_TIMEOUT_SECONDS: float = float(os.getenv("UB_TCP_TIMEOUT", "6.0"))
LIVE_BUS_TIMEOUT_SECONDS: float = float(os.getenv("UB_BUS_TIMEOUT", "6.0"))

# Verified live bus-location command (`05/17` -> `05/18`, protocol version `0x04`)
LIVE_BUS_CMD_MAJOR, LIVE_BUS_CMD_MINOR = _parse_cmd_pair(0x05, 0x17)
LIVE_BUS_RESP_MINOR: int = _parse_hex_byte("UB_BUS_RESP_MINOR", 0x18)
LIVE_BUS_PROTOCOL_VERSION: int = int(os.getenv("UB_BUS_PROTO_VERSION", "4"))

# Request payload packing for live bus query:
#   "route_flag1"      -> struct.pack("<iB", route_id, 1)  (verified 05/17 format)
#   "route_lang"       -> struct.pack("<iB", route_id, language)
#   "route_only"       -> struct.pack("<i", route_id)
#   "route_start_lang" -> struct.pack("<ihB", route_id, 1, language)
LIVE_BUS_BODY_MODE: str = os.getenv("UB_BUS_BODY_MODE", "route_flag1")

# Rate-limiting (hard minimum 5s, default 5s per route)
LIVE_POLL_INTERVAL_SECONDS: float = max(
    5.0, float(os.getenv("UB_POLL_INTERVAL_SECONDS", "5"))
)
DEBUG_PACKET_COOLDOWN_SECONDS: float = 10.0

# Ulaanbaatar coordinate bounds used by the offset discovery scanner & sanity checks
UB_LAT_MIN: float = 47.70
UB_LAT_MAX: float = 48.10
UB_LON_MIN: float = 106.50
UB_LON_MAX: float = 107.30
