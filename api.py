"""FastAPI backend for the personal Ulaanbaatar (UB) Smart Bus tracker.

Endpoints:
    GET  /                         -> Serves the interactive Leaflet web UI (`index.html`)
    GET  /health                   -> Backend + dataset stats + protocol config
    GET  /routes?q=...             -> List and search routes from `data/` CSVs
    GET  /routes/{route_id}        -> Route details + ordered stops (CSV)
    GET  /routes/{route_id}/live   -> Strict 20s per-route cached live GPS buses (+ explicit ?mock=true)
    GET  /routes/{route_id}/buses  -> Alias for `/routes/{route_id}/live`
    POST /debug/packet             -> Rate-limited (15s) raw command tester for protocol inspection

Rate limiting & safety:
    - Never polls `app.uscc.mn:63002` more frequently than once every 20 seconds per route.
    - Never silently falls back to mock data: simulated buses are returned ONLY when `?mock=true`
      is explicitly passed.
"""

from __future__ import annotations

import logging
import math
import threading
import time
from datetime import datetime, timezone
from pathlib import Path
from typing import Any

from fastapi import FastAPI, HTTPException, Query
from fastapi.middleware.cors import CORSMiddleware
from fastapi.responses import FileResponse
from pydantic import BaseModel, Field

from bus_parser import decode_ub_live_buses_0518, parse_live_buses, scan_ub_coordinates
from client import FrameExchange, UBSmartBusClient
from config import (
    DEBUG_PACKET_COOLDOWN_SECONDS,
    LIVE_BUS_BODY_MODE,
    LIVE_BUS_CMD_MAJOR,
    LIVE_BUS_CMD_MINOR,
    LIVE_BUS_PROTOCOL_VERSION,
    LIVE_BUS_RESP_MINOR,
    LIVE_BUS_TIMEOUT_SECONDS,
    LIVE_POLL_INTERVAL_SECONDS,
    TCP_HOST,
    TCP_PORT,
)
from data_loader import DEFAULT_DATA_DIR, TransitDataset, compute_route_directions
from protocol import LANG_MONGOLIAN, ProtocolError, format_hex_dump
from route_geometry import RouteGeometryService, interpolate_along_polyline

logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s [%(levelname)s] %(name)s: %(message)s",
    datefmt="%H:%M:%S",
)
logger = logging.getLogger("ub_bus.api")

BASE_DIR = Path(__file__).resolve().parent
INDEX_HTML = BASE_DIR / "index.html"
STATIC_DIR = BASE_DIR / "static"

# Default Peace Avenue / Central UB corridor used ONLY when ?mock=true is requested
# for a route_id that is not present in the local CSV catalog (e.g. /routes/1/live?mock=true).
FALLBACK_MOCK_STOPS: list[dict[str, Any]] = [
    {"sequence": 1, "name": "Офицеруудын ордон", "latitude": 47.916159, "longitude": 106.970219},
    {"sequence": 2, "name": "Баянзүрх дүүрэг", "latitude": 47.916620, "longitude": 106.964669},
    {"sequence": 3, "name": "Жуковын музей", "latitude": 47.918039, "longitude": 106.948819},
    {"sequence": 4, "name": "Зүүн 4 зам", "latitude": 47.918999, "longitude": 106.941689},
    {"sequence": 5, "name": "МУБИС", "latitude": 47.918109, "longitude": 106.925960},
    {"sequence": 6, "name": "Сүхбаатарын талбай", "latitude": 47.917029, "longitude": 106.917460},
    {"sequence": 7, "name": "Мөнгөн завьяа", "latitude": 47.916589, "longitude": 106.909469},
    {"sequence": 8, "name": "Улсын Их Дэлгүүр", "latitude": 47.915849, "longitude": 106.903540},
    {"sequence": 9, "name": "Баруун 4 зам", "latitude": 47.915160, "longitude": 106.892840},
    {"sequence": 10, "name": "Модны 2", "latitude": 47.919150, "longitude": 106.890919},
    {"sequence": 11, "name": "Москва ресторан", "latitude": 47.922989, "longitude": 106.880949},
    {"sequence": 12, "name": "Өргөө кино театр", "latitude": 47.922820, "longitude": 106.874909},
    {"sequence": 13, "name": "3,4-р хороололын эцэс", "latitude": 47.922559, "longitude": 106.867099},
]


class RoutePollCache:
    """Thread-safe per-route cache enforcing >= 20s minimum polling interval per route."""

    def __init__(self, ttl_seconds: float = LIVE_POLL_INTERVAL_SECONDS) -> None:
        self.ttl_seconds = ttl_seconds
        self._entries: dict[int, tuple[float, dict[str, Any]]] = {}
        self._route_locks: dict[int, threading.Lock] = {}
        self._meta_lock = threading.Lock()

    def _lock_for(self, route_id: int) -> threading.Lock:
        with self._meta_lock:
            lock = self._route_locks.get(route_id)
            if lock is None:
                lock = threading.Lock()
                self._route_locks[route_id] = lock
            return lock

    def get_or_refresh(self, route_id: int, fetcher: Any) -> dict[str, Any]:
        route_lock = self._lock_for(route_id)
        with route_lock:
            now = time.monotonic()
            cached = self._entries.get(route_id)
            if cached is not None:
                ts, payload = cached
                age = now - ts
                if age < self.ttl_seconds:
                    response = dict(payload)
                    response["cached"] = True
                    response["cache_age_seconds"] = round(age, 1)
                    response["next_refresh_in_seconds"] = round(
                        max(0.0, self.ttl_seconds - age), 1
                    )
                    return response

            fresh = fetcher(route_id)
            self._entries[route_id] = (time.monotonic(), fresh)
            response = dict(fresh)
            response["cached"] = False
            response["cache_age_seconds"] = 0.0
            response["next_refresh_in_seconds"] = round(self.ttl_seconds, 1)
            return response


app = FastAPI(
    title="UB Smart Bus Tracker API",
    description="Personal real-time Ulaanbaatar public transit tracker over binary TCP (app.uscc.mn:63002).",
    version="1.1.0",
)

app.add_middleware(
    CORSMiddleware,
    allow_origins=["*"],
    allow_methods=["GET", "POST"],
    allow_headers=["*"],
)

dataset = TransitDataset(DEFAULT_DATA_DIR)
geometry_service = RouteGeometryService()
poll_cache = RoutePollCache(ttl_seconds=LIVE_POLL_INTERVAL_SECONDS)
schedule_cache = RoutePollCache(ttl_seconds=600.0)  # 10-minute cache for 05/25 -> 05/26 schedules
# Shared persistent thread-safe TCP client (avoids repeated handshakes every 5s)
shared_tcp_client = UBSmartBusClient(
    host=TCP_HOST,
    port=TCP_PORT,
    timeout=LIVE_BUS_TIMEOUT_SECONDS,
    hex_logging=True,
)
_debug_lock = threading.Lock()
_last_debug_call = 0.0


def _compass_bearing(lat1: float, lon1: float, lat2: float, lon2: float) -> int:
    """Compute compass bearing in degrees (0=N, 90=E, 180=S, 270=W)."""
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dl = math.radians(lon2 - lon1)
    y = math.sin(dl) * math.cos(p2)
    x = math.cos(p1) * math.sin(p2) - math.sin(p1) * math.cos(p2) * math.cos(dl)
    return int(round((math.degrees(math.atan2(y, x)) + 360.0) % 360.0))


def _generate_mock_buses(route_id: int) -> dict[str, Any]:
    """Generate 3 simulated moving buses along real UB route stops (ONLY when ?mock=true)."""
    stops = dataset.get_route_stations(route_id)
    if len(stops) < 2:
        stops = FALLBACK_MOCK_STOPS
    dirs = compute_route_directions(stops)
    t_seq = dirs["turnaround_seq"]
    cached_geom = geometry_service.get_cached(route_id)
    seg_geoms = (cached_geom or {}).get("segments") or {}

    now_sec = time.time()
    n_segments = len(stops) - 1
    # Complete one stop-to-stop segment every 18 seconds so movement is smooth and visible
    progress_base = (now_sec / 18.0) % n_segments

    plate_suffixes = ["УБА", "УБН", "УБХ"]
    buses: list[dict[str, Any]] = []
    for i in range(3):
        pos = (progress_base + (i * n_segments / 3.0)) % n_segments
        seg_idx = int(pos)
        frac = pos - seg_idx
        a = stops[seg_idx]
        b = stops[min(seg_idx + 1, len(stops) - 1)]

        seq_a = int(a.get("sequence", seg_idx + 1))
        seg_pts = seg_geoms.get(str(seq_a))
        if seg_pts and len(seg_pts) >= 2:
            lat, lon, heading = interpolate_along_polyline(seg_pts, frac)
        else:
            lat1, lon1 = float(a["latitude"]), float(a["longitude"])
            lat2, lon2 = float(b["latitude"]), float(b["longitude"])
            lat = lat1 + (lat2 - lat1) * frac
            lon = lon1 + (lon2 - lon1) * frac
            heading = _compass_bearing(lat1, lon1, lat2, lon2)

        direction = "return" if (t_seq > 0 and seq_a >= t_seq) else "outbound"
        bus_num = 1000 + ((route_id * 7 + i * 137) % 8900)
        plate = f"{bus_num} {plate_suffixes[i]}"
        buses.append(
            {
                "id": f"bus_{i + 1}",
                "bus_id": bus_num,
                "plate_number": plate,
                "lat": round(lat, 6),
                "lon": round(lon, 6),
                "heading": heading,
                "station_seq": seq_a,
                "direction": direction,
                "direction_label": dirs[direction]["label"],
                "current_stop": a.get("name") or a.get("name_en"),
                "next_stop": b.get("name") or b.get("name_en") or f"Stop #{seg_idx + 2}",
                "source": "mock",
            }
        )

    now_iso = datetime.now(timezone.utc).isoformat()
    route = dataset.get_route(route_id)
    return {
        "route_id": route_id,
        "route_name": route["name"] if route else f"Route {route_id}",
        "route_name_en": route["name_en"] if route else f"Route {route_id}",
        "updated_at": now_iso,
        "fetched_at": now_iso,
        "poll_interval_seconds": LIVE_POLL_INTERVAL_SECONDS,
        "mock": True,
        "cached": False,
        "cache_age_seconds": 0.0,
        "next_refresh_in_seconds": round(LIVE_POLL_INTERVAL_SECONDS, 1),
        "status": "mock",
        "bus_count": len(buses),
        "buses": buses,
        "debug_hex": "",
        "error": None,
        "debug": {
            "server": f"{TCP_HOST}:{TCP_PORT} (mock mode — TCP bypassed)",
            "bus_cmd": f"{LIVE_BUS_CMD_MAJOR:02x}/{LIVE_BUS_CMD_MINOR:02x}",
            "handshake_ok": None,
            "note": "Explicit ?mock=true requested; simulating 3 buses along Ulaanbaatar route stops.",
        },
    }


def _poll_route_live(route_id: int) -> dict[str, Any]:
    """Perform one rate-limited live TCP exchange for `route_id` against app.uscc.mn:63002.

    Never silently falls back to mock data.
    """
    updated_at = datetime.now(timezone.utc).isoformat()
    bus_cmd_hex = f"{LIVE_BUS_CMD_MAJOR:02x}/{LIVE_BUS_CMD_MINOR:02x}"
    bus_req_body = UBSmartBusClient.encode_live_bus_body(
        route_id, language=LANG_MONGOLIAN, body_mode=LIVE_BUS_BODY_MODE
    )
    route_stations = dataset.get_route_stations(route_id)

    debug_info: dict[str, Any] = {
        "server": f"{TCP_HOST}:{TCP_PORT}",
        "bus_cmd": f"{bus_cmd_hex} (ver={LIVE_BUS_PROTOCOL_VERSION})",
        "bus_body_mode": LIVE_BUS_BODY_MODE,
        "bus_request_body_hex": bus_req_body.hex(" "),
        "handshake_ok": False,
        "live_route_check": None,
        "bus_exchange": None,
        "coordinate_scan": [],
    }

    bus_exchange: FrameExchange | None = None
    bus_error: str | None = None
    try:
        # If route stops aren't in local CSV yet, fetch them live via 05/13 -> 05/14
        if not route_stations:
            try:
                decoded_st, _ = shared_tcp_client.get_route_stations(
                    route_id, start=1, language=LANG_MONGOLIAN
                )
                route_stations = [
                    {**st, "sequence": idx}
                    for idx, st in enumerate(decoded_st["stations"], start=1)
                ]
            except Exception:
                pass

        bus_exchange = shared_tcp_client.request_live_buses(
            route_id,
            cmd_major=LIVE_BUS_CMD_MAJOR,
            cmd_minor=LIVE_BUS_CMD_MINOR,
            version=LIVE_BUS_PROTOCOL_VERSION,
            language=LANG_MONGOLIAN,
            body_mode=LIVE_BUS_BODY_MODE,
            expected_response=(LIVE_BUS_CMD_MAJOR, LIVE_BUS_RESP_MINOR),
            retries=1,
        )
        debug_info["handshake_ok"] = True
    except TimeoutError:
        bus_error = (
            f"TCP handshake succeeded, but live bus command {bus_cmd_hex} (ver={LIVE_BUS_PROTOCOL_VERSION}, "
            f"body={bus_req_body.hex(' ')}) timed out after {LIVE_BUS_TIMEOUT_SECONDS:.1f}s."
        )
        logger.warning("Route %d: %s", route_id, bus_error)
    except (OSError, ConnectionError, ProtocolError) as exc:
        bus_error = f"TCP/protocol error during {bus_cmd_hex}: {type(exc).__name__}: {exc}"
        logger.error("Route %d: %s", route_id, bus_error)

    # Case A: Live server replied to the bus-location opcode -> decode verified 05/18 or fallback
    if bus_exchange is not None:
        debug_info["bus_exchange"] = bus_exchange.to_debug_dict()
        body = bus_exchange.parsed["body"]

        cached_geom = geometry_service.get_cached(route_id)
        seg_geoms = (cached_geom or {}).get("segments") or None
        decoded_0518 = decode_ub_live_buses_0518(
            body, stations=route_stations, segment_geometries=seg_geoms
        )
        if decoded_0518 is not None:
            return {
                "route_id": route_id,
                "updated_at": updated_at,
                "fetched_at": updated_at,
                "poll_interval_seconds": LIVE_POLL_INTERVAL_SECONDS,
                "mock": False,
                "status": "ok",
                "bus_count": len(decoded_0518),
                "buses": decoded_0518,
                "debug_hex": "",
                "error": None,
                "debug": debug_info,
            }

        scan_hits = scan_ub_coordinates(body, log_matches=True)
        debug_info["coordinate_scan"] = scan_hits
        buses = parse_live_buses(body, stations=route_stations, log_scan=False)

        if buses:
            return {
                "route_id": route_id,
                "updated_at": updated_at,
                "fetched_at": updated_at,
                "poll_interval_seconds": LIVE_POLL_INTERVAL_SECONDS,
                "mock": False,
                "status": "ok",
                "bus_count": len(buses),
                "buses": buses,
                "debug_hex": "",
                "error": None,
                "debug": debug_info,
            }

        raw_preview = bus_exchange.response_raw[:256].hex(" ")
        logger.warning(
            "Route %d (%s -> %s): 0 valid UB bus coordinates decoded.\n%s",
            route_id,
            bus_cmd_hex,
            bus_exchange.parsed["cmd_hex"],
            format_hex_dump(bus_exchange.response_raw, prefix="    "),
        )
        return {
            "route_id": route_id,
            "updated_at": updated_at,
            "fetched_at": updated_at,
            "poll_interval_seconds": LIVE_POLL_INTERVAL_SECONDS,
            "mock": False,
            "status": "unexpected_format",
            "bus_count": 0,
            "buses": [],
            "debug_hex": raw_preview,
            "error": (
                f"Received {len(body)}B from {bus_exchange.parsed['cmd_hex']}, but payload "
                f"did not match 05/18 or UB coordinates. Inspect debug_hex to adjust bus_parser.py."
            ),
            "debug": debug_info,
        }

    # Case B: Live bus opcode timed out — verify live TCP health via 05/13 -> 05/14
    debug_hex_preview = f"TX {bus_cmd_hex}: {bus_req_body.hex(' ')}"
    try:
        with UBSmartBusClient(
            host=TCP_HOST,
            port=TCP_PORT,
            timeout=6.0,
            hex_logging=True,
        ) as verify_client:
            decoded_stations, st_exchange = verify_client.get_route_stations(
                route_id, start=1, language=LANG_MONGOLIAN
            )
            debug_info["handshake_ok"] = True
            debug_info["live_route_check"] = {
                "cmd": "05/13 -> 05/14",
                "total_stations": decoded_stations["total_stations"],
                "page_count": decoded_stations["page_count"],
                "latency_ms": round(st_exchange.latency_ms, 1),
                "crc_status": st_exchange.parsed["crc_status"],
                "response_bytes": len(st_exchange.response_raw),
                "request_hex": st_exchange.request_raw.hex(" "),
                "response_hex_preview": st_exchange.response_raw[:128].hex(" "),
                "sample_stations": [s["name"] for s in decoded_stations["stations"][:5]],
            }
            debug_hex_preview = st_exchange.response_raw[:128].hex(" ")
            status = "bus_opcode_unconfirmed"
    except Exception as verify_exc:
        debug_info["live_route_check"] = {
            "cmd": "05/13 -> 05/14",
            "error": f"{type(verify_exc).__name__}: {verify_exc}",
        }
        status = "server_unreachable"

    return {
        "route_id": route_id,
        "updated_at": updated_at,
        "fetched_at": updated_at,
        "poll_interval_seconds": LIVE_POLL_INTERVAL_SECONDS,
        "mock": False,
        "status": status,
        "bus_count": 0,
        "buses": [],
        "debug_hex": debug_hex_preview,
        "error": bus_error,
        "debug": debug_info,
    }


@app.get("/", include_in_schema=False)
def serve_index() -> FileResponse:
    if not INDEX_HTML.is_file():
        raise HTTPException(status_code=404, detail="index.html not found")
    return FileResponse(INDEX_HTML)


@app.get("/manifest.json", include_in_schema=False)
def serve_manifest() -> FileResponse:
    path = STATIC_DIR / "manifest.json"
    if not path.is_file():
        raise HTTPException(status_code=404, detail="manifest.json not found")
    return FileResponse(path, media_type="application/manifest+json")


@app.get("/sw.js", include_in_schema=False)
def serve_sw() -> FileResponse:
    path = STATIC_DIR / "sw.js"
    if not path.is_file():
        raise HTTPException(status_code=404, detail="sw.js not found")
    return FileResponse(
        path,
        media_type="application/javascript",
        headers={"Cache-Control": "no-cache", "Service-Worker-Allowed": "/"},
    )


@app.get("/icons/{filename}", include_in_schema=False)
def serve_icon(filename: str) -> FileResponse:
    safe_name = Path(filename).name
    path = STATIC_DIR / "icons" / safe_name
    if not path.is_file():
        raise HTTPException(status_code=404, detail="Icon not found")
    media = "image/svg+xml" if safe_name.endswith(".svg") else "image/png"
    return FileResponse(path, media_type=media, headers={"Cache-Control": "public, max-age=86400"})


@app.get("/health")
def health() -> dict[str, Any]:
    return {
        "status": "ok",
        "tcp_target": f"{TCP_HOST}:{TCP_PORT}",
        "poll_interval_seconds": LIVE_POLL_INTERVAL_SECONDS,
        "bus_cmd": f"{LIVE_BUS_CMD_MAJOR:02x}/{LIVE_BUS_CMD_MINOR:02x}",
        "bus_body_mode": LIVE_BUS_BODY_MODE,
        "dataset": dataset.stats(),
    }


@app.get("/routes")
def list_routes(
    q: str = Query(
        default="",
        description="Optional search query (route ID, Mongolian/English name, endpoint)",
    )
) -> dict[str, Any]:
    routes = dataset.list_routes(query=q)
    return {
        "total": len(routes),
        "query": q,
        "dataset": dataset.stats(),
        "routes": routes,
    }


@app.get("/routes/{route_id}")
def get_route_detail(route_id: int) -> dict[str, Any]:
    route = dataset.get_route(route_id)
    stations = dataset.get_route_stations(route_id)
    if route is None and not stations:
        raise HTTPException(
            status_code=404, detail=f"Route {route_id} not found in CSV dataset"
        )
    cached_geom = geometry_service.get_cached(route_id)
    geom_public = None
    if cached_geom is not None:
        geom_public = {
            "source": cached_geom.get("source"),
            "outbound": cached_geom.get("outbound", []),
            "return": cached_geom.get("return", []),
            "distance_km": cached_geom.get("distance_km", {}),
        }
    return {
        "route": route
        or {"route_id": route_id, "name": str(route_id), "name_en": str(route_id)},
        "station_count": len(stations),
        "directions": compute_route_directions(stations),
        "geometry": geom_public,
        "stations": stations,
    }


@app.get("/routes/{route_id}/geometry")
def get_route_geometry(route_id: int) -> dict[str, Any]:
    """Return road-following OSRM polylines (outbound + return), persistently cached on disk."""
    stations = dataset.get_route_stations(route_id)
    if not stations:
        raise HTTPException(
            status_code=404, detail=f"Route {route_id} not found in CSV dataset"
        )
    geom = geometry_service.get_or_fetch(route_id, stations)
    return {
        "route_id": route_id,
        "source": geom.get("source"),
        "turnaround_seq": geom.get("turnaround_seq"),
        "outbound": geom.get("outbound", []),
        "return": geom.get("return", []),
        "distance_km": geom.get("distance_km", {}),
        "point_counts": {
            "outbound": len(geom.get("outbound", [])),
            "return": len(geom.get("return", [])),
        },
    }


def _fetch_route_schedule_live(route_id: int) -> dict[str, Any]:
    """Fetch route operating hours & headway interval via `05/25 -> 05/26`."""
    fetched_at = datetime.now(timezone.utc).isoformat()
    try:
        sched, exchange = shared_tcp_client.get_route_schedule(route_id)
        return {
            "route_id": route_id,
            "fetched_at": fetched_at,
            "status": "ok",
            "schedule": sched,
            "latency_ms": round(exchange.latency_ms, 1),
            "error": None,
        }
    except (OSError, ConnectionError, ProtocolError) as exc:
        logger.warning("Schedule fetch 05/25 failed for route %d: %s", route_id, exc)
        return {
            "route_id": route_id,
            "fetched_at": fetched_at,
            "status": "error",
            "schedule": None,
            "error": f"{type(exc).__name__}: {exc}",
        }


@app.get("/routes/{route_id}/schedule")
def get_route_schedule(route_id: int) -> dict[str, Any]:
    """Return cached route operating hours & headway interval (`05/25 -> 05/26`, 10m cache)."""
    res = schedule_cache.get_or_refresh(route_id, _fetch_route_schedule_live)
    route = dataset.get_route(route_id)
    if route is not None:
        res["route_name"] = route["name"]
        res["route_name_en"] = route["name_en"]
    return res


@app.get("/stops/nearby")
def get_nearby_stops(
    lat: float = Query(..., ge=47.0, le=49.0, description="Latitude in Ulaanbaatar"),
    lon: float = Query(..., ge=105.0, le=109.0, description="Longitude in Ulaanbaatar"),
    radius_m: float = Query(default=600.0, ge=50.0, le=3000.0, description="Search radius in meters"),
    limit: int = Query(default=15, ge=1, le=40, description="Maximum stops to return"),
) -> dict[str, Any]:
    """Find nearest Ulaanbaatar bus stops around (lat, lon) with serving routes."""
    stops = dataset.find_nearby_stops(lat, lon, radius_m=radius_m, limit=limit)
    return {
        "center": {"lat": lat, "lon": lon},
        "radius_m": radius_m,
        "count": len(stops),
        "stops": stops,
    }


@app.get("/routes/{route_id}/live")
def get_route_live(
    route_id: int,
    mock: bool = Query(
        default=False,
        description="Set mock=true explicitly to return 3 simulated moving UB buses for UI testing.",
    ),
    direction: str = Query(
        default="all",
        pattern="^(all|outbound|return)$",
        description="Filter buses by direction: all, outbound (A->B), or return (B->A).",
    ),
) -> dict[str, Any]:
    """Return cached live bus coordinates (refreshed at most once every 10s per route).

    Never silently falls back to mock data; simulated buses are returned ONLY when `mock=true`.
    """
    if mock:
        base = _generate_mock_buses(route_id)
    else:
        base = poll_cache.get_or_refresh(route_id, _poll_route_live)
        route = dataset.get_route(route_id)
        if route is not None:
            base["route_name"] = route["name"]
            base["route_name_en"] = route["name_en"]

    all_buses = list(base.get("buses") or [])
    outbound_count = sum(1 for b in all_buses if b.get("direction") == "outbound")
    return_count = sum(1 for b in all_buses if b.get("direction") == "return")

    if direction in ("outbound", "return"):
        filtered = [b for b in all_buses if b.get("direction") == direction]
    else:
        filtered = all_buses

    result = dict(base)
    result["direction"] = direction
    result["buses"] = filtered
    result["bus_count"] = len(filtered)
    result["direction_counts"] = {
        "all": len(all_buses),
        "outbound": outbound_count,
        "return": return_count,
    }
    stops = dataset.get_route_stations(route_id)
    if stops:
        result["directions"] = compute_route_directions(stops)
    return result


@app.get("/routes/{route_id}/buses")
def get_route_buses_alias(
    route_id: int,
    mock: bool = Query(default=False),
    direction: str = Query(default="all", pattern="^(all|outbound|return)$"),
) -> dict[str, Any]:
    """Backward-compatible alias for `GET /routes/{route_id}/live`."""
    return get_route_live(route_id=route_id, mock=mock, direction=direction)


class DebugPacketRequest(BaseModel):
    cmd: str = Field(..., examples=["05/17"], description="Hex command MAJ/MIN, e.g. 05/17")
    body_hex: str = Field(default="", description="Hex-encoded body bytes (spaces allowed)")
    version: int = Field(default=2, ge=1, le=5, description="Protocol version byte (2 for 05/13, 4 for 05/17)")
    timeout: float = Field(default=5.0, ge=1.0, le=10.0)


@app.post("/debug/packet")
def send_debug_packet(req: DebugPacketRequest) -> dict[str, Any]:
    """Send a single rate-limited raw command to app.uscc.mn:63002 and scan response for UB coords."""
    global _last_debug_call

    try:
        maj_s, min_s = req.cmd.strip().split("/")
        cmd_major = int(maj_s, 16)
        cmd_minor = int(min_s, 16)
        body = bytes.fromhex(req.body_hex.replace(" ", ""))
    except ValueError as exc:
        raise HTTPException(status_code=400, detail=f"Invalid cmd or body_hex: {exc}") from exc

    with _debug_lock:
        elapsed = time.monotonic() - _last_debug_call
        if _last_debug_call > 0 and elapsed < DEBUG_PACKET_COOLDOWN_SECONDS:
            wait = round(DEBUG_PACKET_COOLDOWN_SECONDS - elapsed, 1)
            raise HTTPException(
                status_code=429,
                detail=f"Rate limit active: wait {wait}s before sending another debug packet.",
            )
        _last_debug_call = time.monotonic()

    try:
        with UBSmartBusClient(
            host=TCP_HOST,
            port=TCP_PORT,
            timeout=req.timeout,
            hex_logging=True,
        ) as client:
            exchange = client.request(
                cmd_major, cmd_minor, body, version=req.version, retries=0
            )
            coord_matches = scan_ub_coordinates(exchange.parsed["body"], log_matches=True)
            return {
                "status": "ok",
                "exchange": exchange.to_debug_dict(),
                "coordinate_scan": coord_matches,
                "hex_dump": format_hex_dump(exchange.response_raw),
            }
    except (OSError, ConnectionError, ProtocolError) as exc:
        return {
            "status": "error",
            "cmd": req.cmd,
            "body_hex": body.hex(" "),
            "error": f"{type(exc).__name__}: {exc}",
        }
