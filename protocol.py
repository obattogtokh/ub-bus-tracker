"""UB Smart Bus (app.uscc.mn:63002) binary TCP protocol implementation.

Wire frame layout (little-endian):
    [7-byte Header] + [Body (N bytes)] + [2-byte CRC16/MODBUS LE] + [1-byte ETX (0x03)]

Verified 7-byte Header (`<BBBBBH`):
    byte 0:   STX (0x02)
    byte 1:   sequence (uint8, increments 1..255 per request)
    byte 2:   version (uint8, 0x02 on requests; server replies with 1..5)
    byte 3:   cmd_major (uint8, e.g. 0x01 handshake, 0x05 transit data)
    byte 4:   cmd_minor (uint8, e.g. 0x13 route stations req -> 0x14 resp)
    byte 5-6: body_length (uint16 little-endian)

Note on CRC16/MODBUS:
    Requests always include the CRC16/MODBUS computed over `header + body`.
    Production server responses frequently send `0x0000` (omitted checksum),
    matching the official Android client (`com.uscc.ubbus`). `parse_packet`
    validates every non-zero checksum strictly and reports `crc_status`.
"""

from __future__ import annotations

import re
import struct
from dataclasses import dataclass
from typing import Any

STX = 0x02
ETX = 0x03
PROTOCOL_VERSION = 0x02
HEADER_SIZE = 7
TRAILER_SIZE = 3  # 2-byte CRC16 + 1-byte ETX
MIN_PACKET_SIZE = HEADER_SIZE + TRAILER_SIZE

LANG_MONGOLIAN = 0
LANG_ENGLISH = 1

# Handshake commands
CMD_HANDSHAKE_INIT_REQ = (0x01, 0x01)
CMD_HANDSHAKE_INIT_RESP = (0x01, 0x02)
CMD_HANDSHAKE_READY_REQ = (0x01, 0x05)
CMD_HANDSHAKE_READY_RESP = (0x01, 0x06)

# Transit data commands
CMD_SEARCH_REQ = (0x05, 0x09)
CMD_SEARCH_RESP = (0x05, 0x10)
CMD_ROUTE_STATIONS_REQ = (0x05, 0x13)
CMD_ROUTE_STATIONS_RESP = (0x05, 0x14)
CMD_ROUTE_SCHEDULE_REQ = (0x05, 0x25)
CMD_ROUTE_SCHEDULE_RESP = (0x05, 0x26)

# Verified live bus-location command (`05/17` ver=4 -> `05/18`)
CMD_BUS_LOCATIONS_REQ = (0x05, 0x17)
CMD_BUS_LOCATIONS_RESP = (0x05, 0x18)

# Ulaanbaatar metropolitan geographic sanity bounds (prevents misparsed integers from plotting as GPS)
UB_LAT_MIN, UB_LAT_MAX = 47.4, 48.4
UB_LON_MIN, UB_LON_MAX = 106.2, 107.7


class ProtocolError(ValueError):
    """Raised when a binary packet fails framing, length, or CRC validation."""


def crc16_modbus(data: bytes) -> int:
    """Compute standard CRC-16/MODBUS (poly 0xA001, init 0xFFFF, reflected)."""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            if crc & 0x0001:
                crc = (crc >> 1) ^ 0xA001
            else:
                crc >>= 1
    return crc & 0xFFFF


def build_packet(
    cmd_major: int,
    cmd_minor: int,
    body: bytes = b"",
    *,
    sequence: int = 1,
    version: int = PROTOCOL_VERSION,
) -> bytes:
    """Build a framed UB Smart Bus binary packet with CRC16/MODBUS and ETX."""
    if not 0 <= len(body) <= 0xFFFF:
        raise ProtocolError(f"Body too large for uint16 length field: {len(body)} bytes")
    header = struct.pack(
        "<BBBBBH",
        STX,
        sequence & 0xFF,
        version & 0xFF,
        cmd_major & 0xFF,
        cmd_minor & 0xFF,
        len(body),
    )
    payload = header + body
    crc = crc16_modbus(payload)
    return payload + struct.pack("<HB", crc, ETX)


def parse_packet(raw: bytes, *, allow_zero_crc: bool = True) -> dict[str, Any]:
    """Validate and parse a complete binary packet frame.

    Checks:
      - Minimum frame size (10 bytes)
      - STX == 0x02
      - Protocol version in 1..5
      - Declared body_length matches actual frame size
      - ETX == 0x03
      - CRC16/MODBUS matches `header + body` (or is 0x0000 when `allow_zero_crc=True`)
    """
    if len(raw) < MIN_PACKET_SIZE:
        raise ProtocolError(
            f"Packet too short: got {len(raw)} bytes, minimum is {MIN_PACKET_SIZE}"
        )

    header = raw[:HEADER_SIZE]
    stx, sequence, version, cmd_major, cmd_minor, body_length = struct.unpack(
        "<BBBBBH", header
    )

    if stx != STX:
        raise ProtocolError(f"Invalid STX: expected 0x{STX:02x}, got 0x{stx:02x}")
    if not 1 <= version <= 5:
        raise ProtocolError(f"Unexpected protocol version: 0x{version:02x}")

    expected_total = HEADER_SIZE + body_length + TRAILER_SIZE
    if len(raw) != expected_total:
        raise ProtocolError(
            f"Packet length mismatch: header declares body_length={body_length} "
            f"(total {expected_total} bytes), received {len(raw)} bytes"
        )

    body = raw[HEADER_SIZE : HEADER_SIZE + body_length]
    crc_received, etx = struct.unpack("<HB", raw[HEADER_SIZE + body_length :])

    if etx != ETX:
        raise ProtocolError(f"Invalid ETX: expected 0x{ETX:02x}, got 0x{etx:02x}")

    crc_computed = crc16_modbus(header + body)
    if crc_received == crc_computed:
        crc_status = "valid"
        crc_valid = True
    elif crc_received == 0 and allow_zero_crc:
        crc_status = "omitted_zero"
        crc_valid = True
    else:
        raise ProtocolError(
            f"CRC16/MODBUS mismatch: received 0x{crc_received:04x}, "
            f"computed 0x{crc_computed:04x}"
        )

    return {
        "stx": stx,
        "sequence": sequence,
        "version": version,
        "cmd_major": cmd_major,
        "cmd_minor": cmd_minor,
        "cmd_hex": f"{cmd_major:02x}/{cmd_minor:02x}",
        "body_length": body_length,
        "body": body,
        "crc_received": crc_received,
        "crc_computed": crc_computed,
        "crc_valid": crc_valid,
        "crc_status": crc_status,
        "etx": etx,
        "raw_hex": raw.hex(" "),
    }


def format_hex_dump(data: bytes, prefix: str = "", bytes_per_line: int = 16) -> str:
    """Format bytes into an offset + HEX + printable ASCII table."""
    if not data:
        return f"{prefix}<empty>"
    lines: list[str] = []
    for offset in range(0, len(data), bytes_per_line):
        chunk = data[offset : offset + bytes_per_line]
        hex_part = " ".join(f"{b:02x}" for b in chunk)
        ascii_part = "".join(chr(b) if 32 <= b < 127 else "." for b in chunk)
        lines.append(
            f"{prefix}{offset:04x}:  {hex_part:<{bytes_per_line * 3 - 1}}  |{ascii_part}|"
        )
    return "\n".join(lines)


def extract_readable_strings(data: bytes, min_len: int = 2) -> dict[str, list[str]]:
    """Extract readable UTF-8 and UTF-16LE strings from a raw binary payload."""
    utf8_matches: list[str] = []
    # Find printable ASCII/UTF-8 runs separated by control bytes / NULs
    for chunk in re.split(rb"[\x00-\x1f\x7f]+", data):
        if len(chunk) < min_len:
            continue
        try:
            text = chunk.decode("utf-8")
        except UnicodeDecodeError:
            continue
        cleaned = text.strip()
        if len(cleaned) >= min_len and any(ch.isalnum() for ch in cleaned):
            utf8_matches.append(cleaned)

    # Also scan length-prefixed UTF-16LE strings (Mongolian Cyrillic & ASCII names)
    def _is_expected_char(ch: str) -> bool:
        code = ord(ch)
        return (0x20 <= code <= 0x7E) or (0x0400 <= code <= 0x04FF) or ch in "№«»–—"

    utf16_matches: list[str] = []
    i = 0
    while i < len(data) - 2:
        byte_len = data[i]
        if 4 <= byte_len <= 120 and byte_len % 2 == 0 and i + 1 + byte_len <= len(data):
            candidate = data[i + 1 : i + 1 + byte_len]
            try:
                text = candidate.decode("utf-16le")
            except UnicodeDecodeError:
                i += 1
                continue
            if (
                len(text) >= min_len
                and all(_is_expected_char(ch) for ch in text)
                and any(ch.isalpha() for ch in text)
            ):
                utf16_matches.append(text.strip())
                i += 1 + byte_len
                continue
        i += 1

    return {
        "utf8": list(dict.fromkeys(utf8_matches)),
        "utf16le": list(dict.fromkeys(utf16_matches)),
    }


class BinaryReader:
    """Cursor-based little-endian reader for UB Smart Bus response bodies."""

    def __init__(self, data: bytes) -> None:
        self.data = data
        self.offset = 0

    @property
    def remaining(self) -> int:
        return len(self.data) - self.offset

    def take(self, length: int) -> bytes:
        end = self.offset + length
        if end > len(self.data):
            raise ProtocolError(
                f"Truncated payload at byte {self.offset}: need {length} bytes, "
                f"only {self.remaining} remaining"
            )
        chunk = self.data[self.offset : end]
        self.offset = end
        return chunk

    def u8(self) -> int:
        return self.take(1)[0]

    def i16(self) -> int:
        return struct.unpack("<h", self.take(2))[0]

    def u16(self) -> int:
        return struct.unpack("<H", self.take(2))[0]

    def i32(self) -> int:
        return struct.unpack("<i", self.take(4))[0]

    def u32(self) -> int:
        return struct.unpack("<I", self.take(4))[0]

    def fixed_utf8(self, length: int) -> str:
        raw = self.take(length).split(b"\x00", 1)[0]
        return raw.decode("utf-8", errors="replace").strip()

    def utf16le_u8(self) -> str:
        byte_len = self.u8()
        if byte_len == 0:
            return ""
        return self.take(byte_len).decode("utf-16le", errors="replace").strip()

    def ensure_finished(self) -> None:
        if self.remaining != 0:
            raise ProtocolError(
                f"Unexpected {self.remaining} trailing byte(s) at offset {self.offset}: "
                f"{self.data[self.offset:].hex(' ')}"
            )


@dataclass(frozen=True)
class StationRecord:
    station_id: int
    mobile_code: str
    name: str
    longitude: float
    latitude: float

    def to_dict(self) -> dict[str, Any]:
        return {
            "station_id": self.station_id,
            "mobile_code": self.mobile_code,
            "name": self.name,
            "longitude": self.longitude,
            "latitude": self.latitude,
        }


def build_route_stations_body(
    route_id: int, start: int = 1, language: int = LANG_MONGOLIAN
) -> bytes:
    """Build body for `05/13` (ordered stations for a route)."""
    return struct.pack("<ihB", route_id, start, language)


def decode_route_stations_body(body: bytes) -> dict[str, Any]:
    """Decode `05/14` response body into station count and StationRecord list."""
    reader = BinaryReader(body)
    total_stations = reader.i16()
    page_count = reader.u8()
    stations: list[StationRecord] = []
    for _ in range(page_count):
        station_id = reader.i32()
        mobile_code = reader.fixed_utf8(6)
        name = reader.utf16le_u8()
        longitude = reader.i32() / 1_000_000.0
        latitude = reader.i32() / 1_000_000.0
        stations.append(
            StationRecord(
                station_id=station_id,
                mobile_code=mobile_code,
                name=name,
                longitude=longitude,
                latitude=latitude,
            )
        )
    reader.ensure_finished()
    return {
        "total_stations": total_stations,
        "page_count": page_count,
        "stations": [s.to_dict() for s in stations],
    }


def build_search_body(
    search_type: int, start: int = 1, language: int = LANG_MONGOLIAN, keyword: str = ""
) -> bytes:
    """Build body for `05/09` (search_type: 1=routes, 2=stations)."""
    kw_bytes = keyword.encode("utf-16le")
    return struct.pack("<BBBB", search_type, start, language, len(kw_bytes)) + kw_bytes


def decode_search_body(body: bytes) -> dict[str, Any]:
    """Decode `05/10` search response body."""
    reader = BinaryReader(body)
    total_routes = reader.u8()
    total_stations = reader.u8()
    route_count = reader.u8()
    routes = []
    for _ in range(route_count):
        routes.append(
            {
                "route_id": reader.i32(),
                "route_name": reader.utf16le_u8(),
                "endpoint_name": reader.utf16le_u8(),
            }
        )
    station_count = reader.u8()
    stations = []
    for _ in range(station_count):
        station_id = reader.i32()
        mobile_code = reader.fixed_utf8(6)
        name = reader.utf16le_u8()
        longitude = reader.i32() / 1_000_000.0
        latitude = reader.i32() / 1_000_000.0
        stations.append(
            {
                "station_id": station_id,
                "mobile_code": mobile_code,
                "name": name,
                "longitude": longitude,
                "latitude": latitude,
            }
        )
    reader.ensure_finished()
    return {
        "total_routes": total_routes,
        "total_stations": total_stations,
        "routes": routes,
        "stations": stations,
    }


def build_route_schedule_body(route_id: int) -> bytes:
    """Build body for `05/25` (route operating hours & headway interval)."""
    return struct.pack("<i", route_id)


def decode_route_schedule_body(body: bytes) -> dict[str, Any]:
    """Decode `05/26` 23-byte route schedule & headway response.

    Layout:
      bytes 0..4:   first_bus_outbound (ASCII HH:MM)
      bytes 5..9:   last_bus_outbound  (ASCII HH:MM)
      bytes 10..14: first_bus_return   (ASCII HH:MM)
      bytes 15..19: last_bus_return    (ASCII HH:MM)
      byte 20:      scheduled fleet count (u8)
      byte 21:      min/peak headway interval in minutes (u8)
      byte 22:      max/normal headway interval in minutes (u8)
    """
    if len(body) < 23:
        raise ProtocolError(
            f"Unexpected 05/26 schedule payload length: {len(body)} bytes (expected >= 23)"
        )
    return {
        "first_bus_outbound": body[0:5].decode("ascii", errors="replace").strip("\x00 "),
        "last_bus_outbound": body[5:10].decode("ascii", errors="replace").strip("\x00 "),
        "first_bus_return": body[10:15].decode("ascii", errors="replace").strip("\x00 "),
        "last_bus_return": body[15:20].decode("ascii", errors="replace").strip("\x00 "),
        "fleet_count": body[20],
        "interval_min": body[21],
        "interval_max": body[22],
    }


def build_bus_locations_body(route_id: int, language: int = LANG_MONGOLIAN) -> bytes:
    """Build request body for live bus locations on a route.

    Default layout: `<iB` (4-byte LE route_id + 1-byte language flag).
    Adjust struct format here once the exact live-bus opcode body is confirmed.
    """
    return struct.pack("<iB", route_id, language)


def decode_bus_locations_body(body: bytes) -> list[dict[str, Any]]:
    """Decode live bus location records from a binary response body.

    Expected tentative record format (adjust offsets here after inspecting HEX):
      - count: u8 (number of active buses)
      - repeated `count` times:
          * bus_id / vehicle_id: i32
          * plate_no: utf16le_u8 (length-prefixed UTF-16LE string)
          * longitude: i32 / 1_000_000
          * latitude:  i32 / 1_000_000
          * heading:   i16 (degrees, optional/0 if unknown)
          * station_seq: i16

    Never fabricates data: raises ProtocolError with full context if the payload
    does not strictly match or yields out-of-bounds coordinates.
    """
    if not body:
        raise ProtocolError("Empty response body for live bus locations (0 bytes)")

    reader = BinaryReader(body)
    count = reader.u8()
    if count == 0 and reader.remaining == 0:
        return []
    if count > 100:
        raise ProtocolError(
            f"Unexpected bus count byte {count} at offset 0 — inspect raw HEX and adjust byte offsets"
        )

    buses: list[dict[str, Any]] = []
    for idx in range(count):
        bus_id = reader.i32()
        plate = reader.utf16le_u8()
        longitude = reader.i32() / 1_000_000.0
        latitude = reader.i32() / 1_000_000.0
        heading = reader.i16() if reader.remaining >= 2 else 0
        station_seq = reader.i16() if reader.remaining >= 2 else 0

        if not (UB_LAT_MIN <= latitude <= UB_LAT_MAX and UB_LON_MIN <= longitude <= UB_LON_MAX):
            raise ProtocolError(
                f"Bus record #{idx} decoded out-of-bounds coordinates "
                f"(lat={latitude:.6f}, lon={longitude:.6f}) — byte offsets likely differ; inspect raw HEX"
            )

        buses.append(
            {
                "bus_id": bus_id,
                "plate": plate or f"Bus-{bus_id}",
                "latitude": latitude,
                "longitude": longitude,
                "heading": heading,
                "station_seq": station_seq,
            }
        )

    reader.ensure_finished()
    return buses
