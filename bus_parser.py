"""Live bus binary payload parser and Ulaanbaatar coordinate offset discovery helper.

Verified UB Smart Bus live vehicle payload (`05/18`, protocol version `0x04`):
    byte 0:        count (uint8 — number of active buses on the route)
    count × 11 B:
      bytes 0..1:  stop_seq (uint16 LE — 1-based ordered stop index on the route)
      byte 2:      segment_flag (uint8 — 2 = at/departing stop_seq, 3 = en route to stop_seq+1)
      bytes 3..10: bus_number (8 bytes NUL-padded ASCII, e.g. "01-180", "05-313")

Because `05/18` reports live bus positions relative to the route's ordered stop
sequence, `decode_ub_live_buses_0518()` maps each vehicle directly onto the
route's real Ulaanbaatar GPS stop coordinates and computes compass heading.

Also provides:
  - `scan_ub_coordinates(payload: bytes)`: scans arbitrary binary payloads for
    valid Ulaanbaatar coordinates (`47.70 <= lat <= 48.10`, `106.50 <= lon <= 107.30`)
    across `int32/1e6`, `int32/1e5`, `float32`, `float64`, and ASCII strings.
  - `parse_live_buses(payload: bytes, stations=...)`: decodes `05/18`, then
    structured GPS records, then `scan_ub_coordinates` fallback; never fabricates GPS.
"""

from __future__ import annotations

import logging
import math
import re
import struct
from typing import Any

from config import UB_LAT_MAX, UB_LAT_MIN, UB_LON_MAX, UB_LON_MIN
from data_loader import compute_route_directions
from protocol import BinaryReader, ProtocolError, extract_readable_strings
from route_geometry import interpolate_along_polyline

logger = logging.getLogger("ub_bus.parser")

ASCII_COORD_PAIR_RE = re.compile(
    rb"(?P<a1>(?:47|48|106|107)\.\d{3,8})\s*[,;:/|\s]\s*(?P<a2>(?:47|48|106|107)\.\d{3,8})"
)

SEGMENT_FLAG_LABELS = {
    1: "Approaching stop",
    2: "At stop",
    3: "En route",
}


def is_valid_ub_coord(lat: float, lon: float) -> bool:
    """Return True if (lat, lon) is a finite point inside Ulaanbaatar bounds."""
    if not (math.isfinite(lat) and math.isfinite(lon)):
        return False
    return (UB_LAT_MIN <= lat <= UB_LAT_MAX) and (UB_LON_MIN <= lon <= UB_LON_MAX)


def compass_bearing(lat1: float, lon1: float, lat2: float, lon2: float) -> int | None:
    """Compute compass bearing in degrees (0=N, 90=E, 180=S, 270=W)."""
    if abs(lat2 - lat1) < 1e-7 and abs(lon2 - lon1) < 1e-7:
        return None
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dl = math.radians(lon2 - lon1)
    y = math.sin(dl) * math.cos(p2)
    x = math.cos(p1) * math.sin(p2) - math.sin(p1) * math.cos(p2) * math.cos(dl)
    return int(round((math.degrees(math.atan2(y, x)) + 360.0) % 360.0))


def _haversine_m(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    r = 6_371_000.0
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dp = math.radians(lat2 - lat1)
    dl = math.radians(lon2 - lon1)
    a = math.sin(dp / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
    return 2 * r * math.asin(min(1.0, math.sqrt(a)))


def _infer_nearest_stop(
    lat: float, lon: float, stations: list[dict[str, Any]] | None
) -> tuple[int | None, str | None]:
    """Return (sequence, station_name) of the closest stop if stations are supplied."""
    if not stations:
        return None, None
    best_dist = float("inf")
    best_seq: int | None = None
    best_name: str | None = None
    for idx, st in enumerate(stations, start=1):
        slat = st.get("latitude") or st.get("lat")
        slon = st.get("longitude") or st.get("lon")
        if slat is None or slon is None:
            continue
        d = _haversine_m(lat, lon, float(slat), float(slon))
        if d < best_dist:
            best_dist = d
            best_seq = st.get("sequence", idx)
            best_name = st.get("name") or st.get("name_en")
    return best_seq, best_name


def _station_lat_lon(st: dict[str, Any]) -> tuple[float, float] | None:
    lat = st.get("latitude") if "latitude" in st else st.get("lat")
    lon = st.get("longitude") if "longitude" in st else st.get("lon")
    if lat is None or lon is None:
        return None
    f_lat, f_lon = float(lat), float(lon)
    if not is_valid_ub_coord(f_lat, f_lon):
        return None
    return f_lat, f_lon


def decode_ub_live_buses_0518(
    payload: bytes,
    stations: list[dict[str, Any]] | None = None,
    segment_geometries: dict[str, list[list[float]]] | None = None,
) -> list[dict[str, Any]] | None:
    """Decode verified UB Smart Bus `05/18` live vehicle response body.

    Format:
        byte 0: count (u8)
        count × 11 bytes:
            stop_seq (u16 LE), segment_flag (u8), bus_no (8B NUL-padded ASCII)

    Returns:
        - `list[dict]` (possibly empty when `count == 0`) if payload strictly matches `05/18`.
        - `None` if payload does not match the `05/18` structure.
    """
    if not payload:
        return None

    count = payload[0]
    if len(payload) != 1 + count * 11:
        return None

    # Validate each 11-byte record looks like a genuine 05/18 entry
    raw_records: list[tuple[int, int, str]] = []
    for i in range(count):
        rec = payload[1 + i * 11 : 1 + (i + 1) * 11]
        stop_seq, segment_flag = struct.unpack_from("<HB", rec, 0)
        bus_bytes = rec[3:].split(b"\x00", 1)[0]
        if not bus_bytes or not all(32 <= b < 127 for b in bus_bytes):
            return None
        bus_no = bus_bytes.decode("ascii").strip()
        if not bus_no or stop_seq > 500 or segment_flag > 10:
            return None
        raw_records.append((stop_seq, segment_flag, bus_no))

    if count == 0:
        return []

    # Build ordered lookup for the route's stops (1-based sequence)
    ordered_stops = list(stations or [])
    directions_meta = compute_route_directions(ordered_stops)
    turnaround_seq = directions_meta["turnaround_seq"]
    seq_map: dict[int, dict[str, Any]] = {}
    for idx, st in enumerate(ordered_stops, start=1):
        seq_key = int(st.get("sequence", idx))
        seq_map[seq_key] = st

    # Track duplicates at identical (stop_seq, flag) so stacked buses remain clickable
    slot_counts: dict[tuple[int, int], int] = {}
    buses: list[dict[str, Any]] = []

    for stop_seq, segment_flag, bus_no in raw_records:
        slot = (stop_seq, segment_flag)
        dup_idx = slot_counts.get(slot, 0)
        slot_counts[slot] = dup_idx + 1

        cur_st = seq_map.get(stop_seq)
        if cur_st is None and ordered_stops:
            # Clamp to valid range if server sequence slightly exceeds CSV length
            clamped_idx = max(0, min(len(ordered_stops) - 1, stop_seq - 1))
            cur_st = ordered_stops[clamped_idx]

        nxt_st = seq_map.get(stop_seq + 1)
        prev_st = seq_map.get(stop_seq - 1)

        cur_ll = _station_lat_lon(cur_st) if cur_st else None
        nxt_ll = _station_lat_lon(nxt_st) if nxt_st else None
        prev_ll = _station_lat_lon(prev_st) if prev_st else None

        if cur_ll is None:
            # Cannot place on map without valid station geometry — skip fabricating coords
            logger.warning(
                "05/18 bus %s at stop_seq=%d has no matching stop coordinates",
                bus_no,
                stop_seq,
            )
            continue

        lat, lon = cur_ll
        heading: int | None = None
        seg_pts = (segment_geometries or {}).get(str(stop_seq))
        prev_seg_pts = (segment_geometries or {}).get(str(stop_seq - 1))

        if segment_flag == 3 and nxt_ll is not None:
            # En route between stop_seq and stop_seq + 1 — snap onto real road curve when available
            frac = min(0.85, 0.55 + dup_idx * 0.12)
            if seg_pts and len(seg_pts) >= 2:
                lat, lon, heading = interpolate_along_polyline(seg_pts, frac)
            else:
                lat = cur_ll[0] + (nxt_ll[0] - cur_ll[0]) * frac
                lon = cur_ll[1] + (nxt_ll[1] - cur_ll[1]) * frac
                heading = compass_bearing(cur_ll[0], cur_ll[1], nxt_ll[0], nxt_ll[1])
        elif segment_flag == 1 and prev_ll is not None:
            # Approaching stop_seq from stop_seq - 1
            frac = max(0.2, 0.80 - dup_idx * 0.12)
            if prev_seg_pts and len(prev_seg_pts) >= 2:
                lat, lon, heading = interpolate_along_polyline(prev_seg_pts, frac)
            else:
                lat = prev_ll[0] + (cur_ll[0] - prev_ll[0]) * frac
                lon = prev_ll[1] + (cur_ll[1] - prev_ll[1]) * frac
                heading = compass_bearing(prev_ll[0], prev_ll[1], cur_ll[0], cur_ll[1])
        else:
            # At stop_seq (segment_flag == 2 or terminus)
            if seg_pts and len(seg_pts) >= 2:
                if dup_idx > 0:
                    lat, lon, heading = interpolate_along_polyline(seg_pts, min(0.25, dup_idx * 0.08))
                else:
                    _, _, heading = interpolate_along_polyline(seg_pts, 0.05)
            elif nxt_ll is not None:
                heading = compass_bearing(cur_ll[0], cur_ll[1], nxt_ll[0], nxt_ll[1])
                if dup_idx > 0:
                    lat = cur_ll[0] + (nxt_ll[0] - cur_ll[0]) * min(0.25, dup_idx * 0.08)
                    lon = cur_ll[1] + (nxt_ll[1] - cur_ll[1]) * min(0.25, dup_idx * 0.08)
            elif prev_ll is not None:
                heading = compass_bearing(prev_ll[0], prev_ll[1], cur_ll[0], cur_ll[1])

        cur_name = (cur_st.get("name") or cur_st.get("name_en")) if cur_st else None
        nxt_name = (nxt_st.get("name") or nxt_st.get("name_en")) if nxt_st else cur_name

        # Classify outbound (A -> B) vs return (B -> A)
        if turnaround_seq > 0 and (
            stop_seq > turnaround_seq or (stop_seq == turnaround_seq and segment_flag == 3)
        ):
            direction = "return"
            direction_label = directions_meta["return"]["label"]
        else:
            direction = "outbound"
            direction_label = directions_meta["outbound"]["label"]

        buses.append(
            {
                "id": bus_no,
                "bus_id": bus_no,
                "plate_number": bus_no,
                "lat": round(lat, 6),
                "lon": round(lon, 6),
                "heading": heading,
                "station_seq": stop_seq,
                "segment_flag": segment_flag,
                "movement_status": SEGMENT_FLAG_LABELS.get(segment_flag, f"Status {segment_flag}"),
                "direction": direction,
                "direction_label": direction_label,
                "current_stop": cur_name,
                "next_stop": nxt_name if segment_flag != 1 else cur_name,
                "source": "live:05/18",
            }
        )

    return buses


def scan_ub_coordinates(
    payload: bytes, *, log_matches: bool = True
) -> list[dict[str, Any]]:
    """Scan raw binary payload for valid Ulaanbaatar lat/lon pairs across common encodings.

    Supported encodings:
      - `int32 / 1e6` (LE & BE) — native UB Smart Bus station encoding (lon, lat)
      - `int32 / 1e5` (LE & BE)
      - `float32` (LE & BE)
      - `float64` (LE & BE)
      - `ascii` decimal coordinate pairs

    Logs every discovered match (offset, encoding, order, lat, lon) to the console.
    """
    if not payload:
        return []

    matches: list[dict[str, Any]] = []
    seen_keys: set[tuple[str, int]] = set()

    numeric_specs: list[tuple[str, str, int, float]] = [
        ("int32/1e6_le", "<ii", 8, 1_000_000.0),
        ("int32/1e6_be", ">ii", 8, 1_000_000.0),
        ("int32/1e5_le", "<ii", 8, 100_000.0),
        ("int32/1e5_be", ">ii", 8, 100_000.0),
        ("float32_le", "<ff", 8, 1.0),
        ("float32_be", ">ff", 8, 1.0),
        ("float64_le", "<dd", 16, 1.0),
        ("float64_be", ">dd", 16, 1.0),
    ]

    n = len(payload)
    for enc_name, fmt, pair_size, divisor in numeric_specs:
        if n < pair_size:
            continue
        offset = 0
        while offset <= n - pair_size:
            v1, v2 = struct.unpack_from(fmt, payload, offset)
            a = v1 / divisor
            b = v2 / divisor

            order: str | None = None
            lat = lon = 0.0
            if is_valid_ub_coord(a, b):
                order = "lat,lon"
                lat, lon = a, b
            elif is_valid_ub_coord(b, a):
                order = "lon,lat"
                lat, lon = b, a

            if order is not None and (enc_name, offset) not in seen_keys:
                seen_keys.add((enc_name, offset))
                matches.append(
                    {
                        "offset": offset,
                        "length": pair_size,
                        "encoding": enc_name,
                        "order": order,
                        "lat": round(lat, 6),
                        "lon": round(lon, 6),
                        "raw_hex": payload[offset : offset + pair_size].hex(" "),
                    }
                )
                offset += pair_size
                continue
            offset += 1

    for m in ASCII_COORD_PAIR_RE.finditer(payload):
        try:
            a = float(m.group("a1").decode("ascii"))
            b = float(m.group("a2").decode("ascii"))
        except ValueError:
            continue
        order = None
        lat = lon = 0.0
        if is_valid_ub_coord(a, b):
            order = "lat,lon"
            lat, lon = a, b
        elif is_valid_ub_coord(b, a):
            order = "lon,lat"
            lat, lon = b, a
        if order is not None:
            matches.append(
                {
                    "offset": m.start(),
                    "length": m.end() - m.start(),
                    "encoding": "ascii",
                    "order": order,
                    "lat": round(lat, 6),
                    "lon": round(lon, 6),
                    "raw_hex": m.group(0).hex(" "),
                    "raw_text": m.group(0).decode("ascii", errors="replace"),
                }
            )

    if log_matches:
        if matches:
            logger.info(
                "scan_ub_coordinates: found %d candidate coordinate pair(s) in %d bytes:",
                len(matches),
                len(payload),
            )
            for item in matches:
                logger.info(
                    "  [offset=0x%04x (%d)] enc=%-12s order=%-7s lat=%.6f lon=%.6f hex=%s",
                    item["offset"],
                    item["offset"],
                    item["encoding"],
                    item["order"],
                    item["lat"],
                    item["lon"],
                    item["raw_hex"],
                )
        else:
            logger.info(
                "scan_ub_coordinates: 0 valid Ulaanbaatar coordinates found in %d bytes",
                len(payload),
            )

    return matches


def _try_structured_gps_decode(
    payload: bytes, stations: list[dict[str, Any]] | None
) -> list[dict[str, Any]] | None:
    """Fallback decoder for GPS-bearing structured bus payloads."""
    if not payload:
        return None
    try:
        reader = BinaryReader(payload)
        count = reader.u8()
        if count == 0 and reader.remaining == 0:
            return []
        if count > 100:
            return None

        buses: list[dict[str, Any]] = []
        for _ in range(count):
            bus_id = reader.i32()
            plate = reader.utf16le_u8()
            lon = reader.i32() / 1_000_000.0
            lat = reader.i32() / 1_000_000.0
            heading = reader.i16() if reader.remaining >= 2 else None
            station_seq = reader.i16() if reader.remaining >= 2 else None

            if not is_valid_ub_coord(lat, lon):
                return None

            next_stop = None
            if station_seq is not None and stations:
                for st in stations:
                    if st.get("sequence") == station_seq:
                        next_stop = st.get("name") or st.get("name_en")
                        break
            if next_stop is None:
                inferred_seq, inferred_name = _infer_nearest_stop(lat, lon, stations)
                if station_seq is None:
                    station_seq = inferred_seq
                next_stop = inferred_name

            buses.append(
                {
                    "id": plate or f"bus_{bus_id}",
                    "bus_id": bus_id,
                    "plate_number": plate or None,
                    "lat": round(lat, 6),
                    "lon": round(lon, 6),
                    "heading": heading % 360 if heading is not None else None,
                    "station_seq": station_seq,
                    "next_stop": next_stop,
                    "source": "structured",
                }
            )
        reader.ensure_finished()
        return buses
    except (ProtocolError, UnicodeDecodeError):
        return None


def parse_live_buses(
    payload: bytes,
    *,
    stations: list[dict[str, Any]] | None = None,
    log_scan: bool = True,
) -> list[dict[str, Any]]:
    """Decode active bus positions from a raw binary TCP response body.

    Priority order:
      1. Verified UB Smart Bus `05/18` format (stop_seq + segment_flag + 8B bus_no).
      2. Structured GPS-bearing record layout.
      3. `scan_ub_coordinates()` heuristic extraction (only when real UB coords exist).
    Never fabricates GPS coordinates: returns `[]` if nothing valid is present.
    """
    if not payload:
        return []

    decoded_0518 = decode_ub_live_buses_0518(payload, stations=stations)
    if decoded_0518 is not None:
        return decoded_0518

    structured = _try_structured_gps_decode(payload, stations)
    if structured is not None:
        return structured

    candidates = scan_ub_coordinates(payload, log_matches=log_scan)
    if not candidates:
        return []

    priority = [
        "int32/1e6_le",
        "int32/1e5_le",
        "float64_le",
        "float32_le",
        "ascii",
        "int32/1e6_be",
        "int32/1e5_be",
        "float64_be",
        "float32_be",
    ]
    by_enc: dict[str, list[dict[str, Any]]] = {}
    for c in candidates:
        by_enc.setdefault(c["encoding"], []).append(c)

    chosen_enc = next((enc for enc in priority if enc in by_enc), candidates[0]["encoding"])
    chosen = by_enc[chosen_enc]

    strings = extract_readable_strings(payload)
    plate_candidates = strings["utf16le"] or strings["utf8"]

    buses: list[dict[str, Any]] = []
    for idx, hit in enumerate(chosen):
        plate = plate_candidates[idx] if idx < len(plate_candidates) else None
        seq, next_stop = _infer_nearest_stop(hit["lat"], hit["lon"], stations)

        heading: int | None = None
        after = hit["offset"] + hit["length"]
        if after + 2 <= len(payload) and chosen_enc != "ascii":
            raw_h = struct.unpack_from("<H", payload, after)[0]
            if 0 <= raw_h <= 360:
                heading = raw_h % 360

        buses.append(
            {
                "id": plate or f"bus_{idx + 1}",
                "bus_id": idx + 1,
                "plate_number": plate,
                "lat": hit["lat"],
                "lon": hit["lon"],
                "heading": heading,
                "station_seq": seq,
                "next_stop": next_stop,
                "source": f"heuristic:{chosen_enc}@{hit['offset']}",
            }
        )

    return buses
