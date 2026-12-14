"""Threaded TCP client for the UB Smart Bus binary server (app.uscc.mn:63002).

Features:
  - Automatic session handshake (`01/01` -> `01/02`, `01/05` -> `01/06`)
  - Thread-safe request serialization with lock
  - Socket timeout handling and automatic reconnect on transient disconnects
  - Detailed HEX + ASCII dump logging for every outgoing and incoming frame
"""

from __future__ import annotations

import logging
import socket
import struct
import threading
import time
from dataclasses import dataclass, field
from typing import Any

from config import (
    LIVE_BUS_BODY_MODE,
    LIVE_BUS_CMD_MAJOR,
    LIVE_BUS_CMD_MINOR,
    LIVE_BUS_PROTOCOL_VERSION,
    LIVE_BUS_RESP_MINOR,
    TCP_HOST,
    TCP_PORT,
    TCP_TIMEOUT_SECONDS,
)
from protocol import (
    CMD_HANDSHAKE_INIT_REQ,
    CMD_HANDSHAKE_INIT_RESP,
    CMD_HANDSHAKE_READY_REQ,
    CMD_HANDSHAKE_READY_RESP,
    CMD_ROUTE_SCHEDULE_REQ,
    CMD_ROUTE_SCHEDULE_RESP,
    CMD_ROUTE_STATIONS_REQ,
    CMD_ROUTE_STATIONS_RESP,
    CMD_SEARCH_REQ,
    CMD_SEARCH_RESP,
    HEADER_SIZE,
    LANG_MONGOLIAN,
    PROTOCOL_VERSION,
    TRAILER_SIZE,
    ProtocolError,
    build_bus_locations_body,
    build_packet,
    build_route_schedule_body,
    build_route_stations_body,
    build_search_body,
    decode_route_schedule_body,
    decode_route_stations_body,
    decode_search_body,
    extract_readable_strings,
    format_hex_dump,
    parse_packet,
)

DEFAULT_HOST = TCP_HOST
DEFAULT_PORT = TCP_PORT
DEFAULT_TIMEOUT = TCP_TIMEOUT_SECONDS

logger = logging.getLogger("ub_bus.client")


@dataclass
class FrameExchange:
    """Captures full wire-level details of one request/response exchange."""

    request_cmd: str
    request_raw: bytes
    response_raw: bytes
    parsed: dict[str, Any]
    latency_ms: float
    strings: dict[str, list[str]] = field(default_factory=dict)

    def to_debug_dict(self) -> dict[str, Any]:
        return {
            "request_cmd": self.request_cmd,
            "request_bytes": len(self.request_raw),
            "request_hex": self.request_raw.hex(" "),
            "response_cmd": self.parsed["cmd_hex"],
            "response_bytes": len(self.response_raw),
            "response_body_length": self.parsed["body_length"],
            "response_crc_status": self.parsed["crc_status"],
            "response_hex": self.response_raw.hex(" "),
            "response_body_hex": self.parsed["body"].hex(" "),
            "latency_ms": round(self.latency_ms, 1),
            "extracted_strings": self.strings,
        }


class UBSmartBusClient:
    """Thread-safe raw TCP client for UB Smart Bus (`app.uscc.mn:63002`)."""

    def __init__(
        self,
        host: str = DEFAULT_HOST,
        port: int = DEFAULT_PORT,
        timeout: float = DEFAULT_TIMEOUT,
        device_id: str = "UBBusTrackerPersonal",
        hex_logging: bool = True,
    ) -> None:
        self.host = host
        self.port = port
        self.timeout = timeout
        self.device_id = device_id
        self.hex_logging = hex_logging

        self._sock: socket.socket | None = None
        self._sequence = 0
        self._lock = threading.Lock()
        self._connected = False

    def __enter__(self) -> "UBSmartBusClient":
        return self

    def __exit__(self, *_: object) -> None:
        self.close()

    def _next_sequence(self) -> int:
        self._sequence = (self._sequence % 255) + 1
        return self._sequence

    def _log_frame(self, direction: str, cmd_major: int, cmd_minor: int, raw: bytes) -> None:
        if not self.hex_logging:
            return
        dump = format_hex_dump(raw, prefix="    ")
        logger.info(
            "[%s] cmd=%02x/%02x (%d bytes)\n%s",
            direction,
            cmd_major,
            cmd_minor,
            len(raw),
            dump,
        )

    def _read_exact(self, length: int) -> bytes:
        assert self._sock is not None
        chunks: list[bytes] = []
        remaining = length
        while remaining > 0:
            chunk = self._sock.recv(remaining)
            if not chunk:
                raise ConnectionError(
                    f"Server {self.host}:{self.port} closed connection "
                    f"(received {length - remaining}/{length} bytes)"
                )
            chunks.append(chunk)
            remaining -= len(chunk)
        return b"".join(chunks)

    def _send_and_recv_unlocked(
        self,
        cmd_major: int,
        cmd_minor: int,
        body: bytes = b"",
        expected_response: tuple[int, int] | None = None,
        version: int = PROTOCOL_VERSION,
    ) -> FrameExchange:
        if self._sock is None:
            raise ConnectionError("TCP socket is not connected")

        seq = self._next_sequence()
        req_raw = build_packet(cmd_major, cmd_minor, body, sequence=seq, version=version)
        self._log_frame("TX ->", cmd_major, cmd_minor, req_raw)

        started = time.perf_counter()
        self._sock.sendall(req_raw)

        header = self._read_exact(HEADER_SIZE)
        body_length = struct.unpack_from("<H", header, 5)[0]
        tail = self._read_exact(body_length + TRAILER_SIZE)
        resp_raw = header + tail
        latency_ms = (time.perf_counter() - started) * 1000.0

        resp_major, resp_minor = header[3], header[4]
        self._log_frame("<- RX", resp_major, resp_minor, resp_raw)

        parsed = parse_packet(resp_raw)
        if expected_response is not None:
            exp_major, exp_minor = expected_response
            if (parsed["cmd_major"], parsed["cmd_minor"]) != (exp_major, exp_minor):
                raise ProtocolError(
                    f"Unexpected response command {parsed['cmd_hex']} "
                    f"(expected {exp_major:02x}/{exp_minor:02x}); "
                    f"raw_hex={resp_raw.hex(' ')}"
                )

        strings = extract_readable_strings(parsed["body"])
        return FrameExchange(
            request_cmd=f"{cmd_major:02x}/{cmd_minor:02x}",
            request_raw=req_raw,
            response_raw=resp_raw,
            parsed=parsed,
            latency_ms=latency_ms,
            strings=strings,
        )

    def _connect_unlocked(self) -> list[FrameExchange]:
        self._close_unlocked()
        logger.info("Connecting TCP to %s:%d (timeout=%.1fs)...", self.host, self.port, self.timeout)
        sock = socket.create_connection((self.host, self.port), timeout=self.timeout)
        sock.settimeout(self.timeout)
        self._sock = sock
        self._sequence = 0

        # Perform the 2-step UB Smart Bus session handshake required before data queries
        device_bytes = self.device_id.encode("ascii", errors="ignore")[:50].ljust(50, b"\x00")
        init_body = device_bytes + b"04"
        hs1 = self._send_and_recv_unlocked(
            *CMD_HANDSHAKE_INIT_REQ,
            body=init_body,
            expected_response=CMD_HANDSHAKE_INIT_RESP,
        )
        hs2 = self._send_and_recv_unlocked(
            *CMD_HANDSHAKE_READY_REQ,
            body=b"",
            expected_response=CMD_HANDSHAKE_READY_RESP,
        )
        self._connected = True
        logger.info("Handshake succeeded (01/02 & 01/06).")
        return [hs1, hs2]

    def _close_unlocked(self) -> None:
        self._connected = False
        if self._sock is not None:
            try:
                self._sock.close()
            except OSError:
                pass
            self._sock = None

    def connect(self) -> list[FrameExchange]:
        """Open TCP connection and execute session handshake."""
        with self._lock:
            return self._connect_unlocked()

    def close(self) -> None:
        """Close the active TCP connection."""
        with self._lock:
            self._close_unlocked()

    def request(
        self,
        cmd_major: int,
        cmd_minor: int,
        body: bytes = b"",
        *,
        expected_response: tuple[int, int] | None = None,
        version: int = PROTOCOL_VERSION,
        retries: int = 1,
    ) -> FrameExchange:
        """Send a framed command and return the validated response exchange."""
        with self._lock:
            last_error: Exception | None = None
            for attempt in range(retries + 1):
                try:
                    if not self._connected or self._sock is None:
                        self._connect_unlocked()
                    return self._send_and_recv_unlocked(
                        cmd_major,
                        cmd_minor,
                        body,
                        expected_response=expected_response,
                        version=version,
                    )
                except (OSError, ConnectionError, ProtocolError) as exc:
                    last_error = exc
                    logger.warning(
                        "Exchange %02x/%02x failed on attempt %d/%d: %s",
                        cmd_major,
                        cmd_minor,
                        attempt + 1,
                        retries + 1,
                        exc,
                    )
                    self._close_unlocked()
                    if attempt < retries:
                        time.sleep(0.5)
            assert last_error is not None
            raise last_error

    def get_route_stations(
        self,
        route_id: int,
        *,
        start: int = 1,
        language: int = LANG_MONGOLIAN,
    ) -> tuple[dict[str, Any], FrameExchange]:
        """Request one page of ordered stations for a route (`05/13` -> `05/14`)."""
        body = build_route_stations_body(route_id, start=start, language=language)
        exchange = self.request(
            *CMD_ROUTE_STATIONS_REQ,
            body=body,
            expected_response=CMD_ROUTE_STATIONS_RESP,
        )
        decoded = decode_route_stations_body(exchange.parsed["body"])
        return decoded, exchange

    def get_route_schedule(self, route_id: int) -> tuple[dict[str, Any], FrameExchange]:
        """Fetch route operating hours & headway interval (`05/25` ver=1 -> `05/26`)."""
        body = build_route_schedule_body(route_id)
        exchange = self.request(
            *CMD_ROUTE_SCHEDULE_REQ,
            body=body,
            expected_response=CMD_ROUTE_SCHEDULE_RESP,
            version=1,
        )
        decoded = decode_route_schedule_body(exchange.parsed["body"])
        return decoded, exchange

    def search(
        self,
        search_type: int = 1,
        *,
        start: int = 1,
        language: int = LANG_MONGOLIAN,
        keyword: str = "",
    ) -> tuple[dict[str, Any], FrameExchange]:
        """Search routes (type=1) or stations (type=2) via `05/09` -> `05/10`."""
        body = build_search_body(search_type, start=start, language=language, keyword=keyword)
        exchange = self.request(
            *CMD_SEARCH_REQ,
            body=body,
            expected_response=CMD_SEARCH_RESP,
        )
        decoded = decode_search_body(exchange.parsed["body"])
        return decoded, exchange

    @staticmethod
    def encode_live_bus_body(
        route_id: int,
        *,
        language: int = LANG_MONGOLIAN,
        body_mode: str = LIVE_BUS_BODY_MODE,
    ) -> bytes:
        """Build the request body for live active buses based on `config.LIVE_BUS_BODY_MODE`."""
        if body_mode == "route_flag1":
            return struct.pack("<iB", route_id, 1)
        if body_mode == "route_only":
            return struct.pack("<i", route_id)
        if body_mode == "route_start_lang":
            return build_route_stations_body(route_id, start=1, language=language)
        return build_bus_locations_body(route_id, language=language)

    def request_live_buses(
        self,
        route_id: int,
        *,
        cmd_major: int | None = None,
        cmd_minor: int | None = None,
        version: int | None = None,
        language: int = LANG_MONGOLIAN,
        body_mode: str = LIVE_BUS_BODY_MODE,
        body: bytes | None = None,
        expected_response: tuple[int, int] | None = None,
        retries: int = 1,
    ) -> FrameExchange:
        """Send a configurable live active-bus request (`05/17` ver=4 -> `05/18`) for `route_id`.

        Defaults (`cmd_major`, `cmd_minor`, `version`, `body_mode`) are loaded from `config.py`.
        """
        major = LIVE_BUS_CMD_MAJOR if cmd_major is None else cmd_major
        minor = LIVE_BUS_CMD_MINOR if cmd_minor is None else cmd_minor
        proto_ver = LIVE_BUS_PROTOCOL_VERSION if version is None else version
        exp_resp = expected_response
        if exp_resp is None and (major, minor) == (LIVE_BUS_CMD_MAJOR, LIVE_BUS_CMD_MINOR):
            exp_resp = (major, LIVE_BUS_RESP_MINOR)
        req_body = (
            body
            if body is not None
            else self.encode_live_bus_body(route_id, language=language, body_mode=body_mode)
        )
        return self.request(
            major,
            minor,
            req_body,
            expected_response=exp_resp,
            version=proto_ver,
            retries=retries,
        )
