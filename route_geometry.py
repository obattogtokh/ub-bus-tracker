"""Road-following route geometry service backed by OSRM + persistent disk cache.

Turns straight stop-to-stop chords into real Ulaanbaatar street polylines for both
outbound (A -> B) and return (B -> A) halves, and stores per-leg road segments
(`stop[seq] -> stop[seq+1]`) so en-route buses snap directly onto actual roads.

Cache location: `data/geometry_cache/{route_id}.json` (permanent per route once fetched).
"""

from __future__ import annotations

import json
import logging
import math
import threading
import urllib.error
import urllib.request
from pathlib import Path
from typing import Any

from data_loader import DEFAULT_DATA_DIR, compute_route_directions

logger = logging.getLogger("ub_bus.geometry")

OSRM_BASE_URL = "https://router.project-osrm.org/route/v1/driving"
DEFAULT_CACHE_DIR = DEFAULT_DATA_DIR / "geometry_cache"
# Stay well under public OSRM URL length & waypoint limits
MAX_WAYPOINTS_PER_CALL = 60


def _haversine_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    r = 6_371_000.0
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dp = p2 - p1
    dl = math.radians(lon2 - lon1)
    a = math.sin(dp / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
    return 2.0 * r * math.asin(min(1.0, math.sqrt(a)))


def _bearing_deg(lat1: float, lon1: float, lat2: float, lon2: float) -> int | None:
    if abs(lat2 - lat1) < 1e-7 and abs(lon2 - lon1) < 1e-7:
        return None
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dl = math.radians(lon2 - lon1)
    y = math.sin(dl) * math.cos(p2)
    x = math.cos(p1) * math.sin(p2) - math.sin(p1) * math.cos(p2) * math.cos(dl)
    return int(round((math.degrees(math.atan2(y, x)) + 360.0) % 360.0))


def interpolate_along_polyline(
    points: list[list[float]], fraction: float
) -> tuple[float, float, int | None]:
    """Return `(lat, lon, heading_deg)` at `fraction` (0..1) of total polyline length."""
    if not points:
        raise ValueError("Empty polyline")
    if len(points) == 1:
        return points[0][0], points[0][1], None

    clamped = max(0.0, min(1.0, fraction))
    seg_lengths: list[float] = []
    total_len = 0.0
    for i in range(len(points) - 1):
        d = _haversine_m(points[i][0], points[i][1], points[i + 1][0], points[i + 1][1])
        seg_lengths.append(d)
        total_len += d

    if total_len < 1e-3:
        return points[0][0], points[0][1], _bearing_deg(
            points[0][0], points[0][1], points[-1][0], points[-1][1]
        )

    target_dist = total_len * clamped
    acc = 0.0
    for i, d in enumerate(seg_lengths):
        if acc + d >= target_dist or i == len(seg_lengths) - 1:
            local_t = (target_dist - acc) / d if d > 1e-6 else 0.0
            local_t = max(0.0, min(1.0, local_t))
            lat1, lon1 = points[i]
            lat2, lon2 = points[i + 1]
            lat = lat1 + (lat2 - lat1) * local_t
            lon = lon1 + (lon2 - lon1) * local_t
            heading = _bearing_deg(lat1, lon1, lat2, lon2)
            return lat, lon, heading
        acc += d

    return points[-1][0], points[-1][1], _bearing_deg(
        points[-2][0], points[-2][1], points[-1][0], points[-1][1]
    )


def _dedupe_latlon(coords: list[list[float]]) -> list[list[float]]:
    out: list[list[float]] = []
    for pt in coords:
        if not out or abs(out[-1][0] - pt[0]) > 1e-6 or abs(out[-1][1] - pt[1]) > 1e-6:
            out.append([round(pt[0], 6), round(pt[1], 6)])
    return out


def _extract_leg_latlon(leg: dict[str, Any]) -> list[list[float]]:
    """Extract ordered [lat, lon] road coordinates for one OSRM leg from its steps."""
    pts: list[list[float]] = []
    for step in leg.get("steps") or []:
        geom = step.get("geometry") or {}
        for lon, lat in geom.get("coordinates") or []:
            pts.append([float(lat), float(lon)])
    return _dedupe_latlon(pts)


def _fetch_osrm_half(
    stops: list[dict[str, Any]], *, timeout: float = 10.0
) -> tuple[list[list[float]], dict[str, list[list[float]]], float]:
    """Query OSRM driving route for a sequence of stops.

    Returns `(full_polyline_latlon, per_seq_segments, total_distance_m)`.
    Chunks automatically if `len(stops) > MAX_WAYPOINTS_PER_CALL`.
    """
    if len(stops) < 2:
        pts = [[float(s["latitude"]), float(s["longitude"])] for s in stops]
        return pts, {}, 0.0

    full_coords: list[list[float]] = []
    segments: dict[str, list[list[float]]] = {}
    total_dist = 0.0

    start_idx = 0
    while start_idx < len(stops) - 1:
        end_idx = min(len(stops), start_idx + MAX_WAYPOINTS_PER_CALL)
        chunk = stops[start_idx:end_idx]

        coord_str = ";".join(
            f"{float(s['longitude']):.6f},{float(s['latitude']):.6f}" for s in chunk
        )
        url = (
            f"{OSRM_BASE_URL}/{coord_str}"
            "?overview=full&geometries=geojson&steps=true&continue_straight=true"
        )
        req = urllib.request.Request(url, headers={"User-Agent": "UBBusTrackerPersonal/1.0"})
        with urllib.request.urlopen(req, timeout=timeout) as resp:
            payload = json.loads(resp.read())

        if payload.get("code") != "Ok" or not payload.get("routes"):
            raise RuntimeError(f"OSRM returned code={payload.get('code')!r}")

        route = payload["routes"][0]
        total_dist += float(route.get("distance", 0.0))

        # Assemble per-stop-leg road polylines
        legs = route.get("legs") or []
        for i, leg in enumerate(legs):
            if i >= len(chunk) - 1:
                break
            seq_key = str(int(chunk[i]["sequence"]))
            leg_pts = _extract_leg_latlon(leg)
            if len(leg_pts) >= 2:
                segments[seq_key] = leg_pts
            else:
                segments[seq_key] = [
                    [float(chunk[i]["latitude"]), float(chunk[i]["longitude"])],
                    [float(chunk[i + 1]["latitude"]), float(chunk[i + 1]["longitude"])],
                ]

        # Full overview polyline (GeoJSON is [lon, lat] -> convert to Leaflet [lat, lon])
        geom_coords = (route.get("geometry") or {}).get("coordinates") or []
        chunk_pts = [[float(lat), float(lon)] for lon, lat in geom_coords]
        full_coords.extend(chunk_pts)

        if end_idx >= len(stops):
            break
        # Overlap by 1 stop so chunks join seamlessly
        start_idx = end_idx - 1

    return _dedupe_latlon(full_coords), segments, total_dist


class RouteGeometryService:
    """Fetches and persistently caches road-following OSRM geometry per route."""

    def __init__(self, cache_dir: Path | str = DEFAULT_CACHE_DIR) -> None:
        self.cache_dir = Path(cache_dir)
        self.cache_dir.mkdir(parents=True, exist_ok=True)
        self._mem: dict[int, dict[str, Any]] = {}
        self._locks: dict[int, threading.Lock] = {}
        self._meta_lock = threading.Lock()

    def _lock_for(self, route_id: int) -> threading.Lock:
        with self._meta_lock:
            lock = self._locks.get(route_id)
            if lock is None:
                lock = threading.Lock()
                self._locks[route_id] = lock
            return lock

    def _cache_path(self, route_id: int) -> Path:
        return self.cache_dir / f"{route_id}.json"

    def get_cached(self, route_id: int) -> dict[str, Any] | None:
        """Return cached geometry from memory or disk without making any network call."""
        if route_id in self._mem:
            return self._mem[route_id]
        path = self._cache_path(route_id)
        if path.is_file():
            try:
                data = json.loads(path.read_text(encoding="utf-8"))
                self._mem[route_id] = data
                return data
            except Exception as exc:
                logger.warning("Corrupt geometry cache %s: %s", path, exc)
        return None

    def get_or_fetch(
        self, route_id: int, stations: list[dict[str, Any]]
    ) -> dict[str, Any]:
        """Return road-following outbound/return geometry + per-leg segments for `route_id`."""
        cached = self.get_cached(route_id)
        if cached is not None:
            return cached

        with self._lock_for(route_id):
            cached = self.get_cached(route_id)
            if cached is not None:
                return cached

            if len(stations) < 2:
                return {
                    "route_id": route_id,
                    "source": "empty",
                    "outbound": [],
                    "return": [],
                    "segments": {},
                    "distance_km": {"outbound": 0.0, "return": 0.0},
                }

            dirs = compute_route_directions(stations)
            t_seq = dirs["turnaround_seq"]
            outbound_stops = [s for s in stations if int(s["sequence"]) <= t_seq]
            return_stops = [s for s in stations if int(s["sequence"]) >= t_seq]

            try:
                out_poly, out_segs, out_dist = _fetch_osrm_half(outbound_stops)
                ret_poly, ret_segs, ret_dist = _fetch_osrm_half(return_stops)

                segments = {}
                segments.update(out_segs)
                segments.update(ret_segs)

                result = {
                    "route_id": route_id,
                    "source": "osrm",
                    "turnaround_seq": t_seq,
                    "outbound": out_poly,
                    "return": ret_poly,
                    "segments": segments,
                    "distance_km": {
                        "outbound": round(out_dist / 1000.0, 2),
                        "return": round(ret_dist / 1000.0, 2),
                    },
                }
                self._mem[route_id] = result
                self._cache_path(route_id).write_text(
                    json.dumps(result, separators=(",", ":")), encoding="utf-8"
                )
                logger.info(
                    "Cached OSRM road geometry for route %d: out=%d pts (%.2f km), ret=%d pts (%.2f km)",
                    route_id,
                    len(out_poly),
                    result["distance_km"]["outbound"],
                    len(ret_poly),
                    result["distance_km"]["return"],
                )
                return result
            except (urllib.error.URLError, TimeoutError, RuntimeError, OSError) as exc:
                logger.warning(
                    "OSRM routing failed for route %d (%s); returning straight fallback without caching",
                    route_id,
                    exc,
                )
                out_poly = [[float(s["latitude"]), float(s["longitude"])] for s in outbound_stops]
                ret_poly = [[float(s["latitude"]), float(s["longitude"])] for s in return_stops]
                return {
                    "route_id": route_id,
                    "source": "straight_fallback",
                    "turnaround_seq": t_seq,
                    "outbound": out_poly,
                    "return": ret_poly,
                    "segments": {},
                    "distance_km": {"outbound": 0.0, "return": 0.0},
                    "error": str(exc),
                }
