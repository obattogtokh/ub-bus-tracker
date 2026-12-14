"""Static route and station CSV loader (compatible with `iebb/card-stations`).

Expected directory layout under `data/`:
    data/lines.csv                  -> code,name,name_en,data_source
    data/line-stops.csv             -> line_code,code,sequence,data_source
    data/stations/ulaanbaatar.csv   -> code,name,name_en,line_code,latitude,longitude,data_source
"""

from __future__ import annotations

import csv
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Any

DEFAULT_DATA_DIR = Path(__file__).resolve().parent / "data"


def _haversine_meters(lat1: float, lon1: float, lat2: float, lon2: float) -> float:
    earth_r = 6_371_000.0
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dp = p2 - p1
    dl = math.radians(lon2 - lon1)
    a = math.sin(dp / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
    return 2.0 * earth_r * math.asin(min(1.0, math.sqrt(a)))


def compute_route_directions(stations: list[dict[str, Any]]) -> dict[str, Any]:
    """Split an ordered UB bus route into outbound (A->B) and return (B->A) halves.

    Detects the turnaround terminus geometrically as the stop farthest from stop #1
    within the interior of the route.
    """
    if not stations:
        return {
            "turnaround_seq": 0,
            "outbound": {"label": "", "from": "", "to": "", "start_seq": 0, "end_seq": 0, "stop_count": 0},
            "return": {"label": "", "from": "", "to": "", "start_seq": 0, "end_seq": 0, "stop_count": 0},
        }

    if len(stations) < 3:
        first_name = stations[0].get("name") or stations[0].get("name_en") or ""
        last_name = stations[-1].get("name") or stations[-1].get("name_en") or ""
        t_seq = int(stations[-1].get("sequence", len(stations)))
        return {
            "turnaround_seq": t_seq,
            "outbound": {
                "label": f"{first_name} → {last_name}",
                "from": first_name,
                "to": last_name,
                "start_seq": int(stations[0].get("sequence", 1)),
                "end_seq": t_seq,
                "stop_count": len(stations),
            },
            "return": {
                "label": f"{last_name} → {first_name}",
                "from": last_name,
                "to": first_name,
                "start_seq": t_seq,
                "end_seq": t_seq,
                "stop_count": 0,
            },
        }

    origin = stations[0]
    o_lat = float(origin.get("latitude", origin.get("lat", 0.0)))
    o_lon = float(origin.get("longitude", origin.get("lon", 0.0)))

    # Search interior stops (15%..85% of list) for the farthest physical terminus
    lo = max(1, int(len(stations) * 0.15))
    hi = min(len(stations) - 1, max(lo + 1, int(len(stations) * 0.85)))
    best_idx = lo
    best_dist = -1.0
    for idx in range(lo, hi):
        st = stations[idx]
        lat = float(st.get("latitude", st.get("lat", 0.0)))
        lon = float(st.get("longitude", st.get("lon", 0.0)))
        d = _haversine_meters(o_lat, o_lon, lat, lon)
        if d > best_dist:
            best_dist = d
            best_idx = idx

    first_st = stations[0]
    turn_st = stations[best_idx]
    last_st = stations[-1]

    first_seq = int(first_st.get("sequence", 1))
    turn_seq = int(turn_st.get("sequence", best_idx + 1))
    last_seq = int(last_st.get("sequence", len(stations)))

    first_name = first_st.get("name") or first_st.get("name_en") or f"Stop #{first_seq}"
    turn_name = turn_st.get("name") or turn_st.get("name_en") or f"Stop #{turn_seq}"
    last_name = last_st.get("name") or last_st.get("name_en") or first_name

    return {
        "turnaround_seq": turn_seq,
        "outbound": {
            "label": f"{first_name} → {turn_name}",
            "from": first_name,
            "to": turn_name,
            "start_seq": first_seq,
            "end_seq": turn_seq,
            "stop_count": best_idx + 1,
        },
        "return": {
            "label": f"{turn_name} → {last_name}",
            "from": turn_name,
            "to": last_name,
            "start_seq": turn_seq,
            "end_seq": last_seq,
            "stop_count": len(stations) - best_idx,
        },
    }


@dataclass(frozen=True)
class Station:
    code: int
    name: str
    name_en: str
    latitude: float
    longitude: float
    line_codes: tuple[int, ...] = ()
    data_source: str = ""

    def to_dict(self, sequence: int | None = None) -> dict[str, Any]:
        out: dict[str, Any] = {
            "station_id": self.code,
            "name": self.name,
            "name_en": self.name_en,
            "latitude": self.latitude,
            "longitude": self.longitude,
        }
        if sequence is not None:
            out["sequence"] = sequence
        return out


@dataclass(frozen=True)
class Route:
    code: int
    name: str
    name_en: str
    data_source: str = ""
    stop_count: int = 0
    start_station: str = ""
    end_station: str = ""

    def to_dict(self) -> dict[str, Any]:
        return {
            "route_id": self.code,
            "name": self.name,
            "name_en": self.name_en,
            "stop_count": self.stop_count,
            "start_station": self.start_station,
            "end_station": self.end_station,
            "data_source": self.data_source,
        }


class TransitDataset:
    """In-memory index of Ulaanbaatar routes, stops, and ordered route-stop sequences."""

    def __init__(self, data_dir: Path | str = DEFAULT_DATA_DIR) -> None:
        self.data_dir = Path(data_dir)
        self.routes: dict[int, Route] = {}
        self.stations: dict[int, Station] = {}
        self.route_stops: dict[int, list[tuple[int, int]]] = {}  # route_id -> [(seq, station_id)]
        self.station_routes: dict[int, set[int]] = {}  # station_id -> {route_id, ...}
        self.reload()

    def reload(self) -> None:
        self.routes.clear()
        self.stations.clear()
        self.route_stops.clear()
        self.station_routes.clear()

        self._load_stations()
        self._load_line_stops()
        self._load_lines()
        self._build_station_route_index()

    def _build_station_route_index(self) -> None:
        for st_id, st in self.stations.items():
            if st.line_codes:
                self.station_routes.setdefault(st_id, set()).update(st.line_codes)
        for route_id, pairs in self.route_stops.items():
            for _, st_id in pairs:
                self.station_routes.setdefault(st_id, set()).add(route_id)

    def _load_stations(self) -> None:
        stations_dir = self.data_dir / "stations"
        candidates: list[Path] = []
        if stations_dir.is_dir():
            candidates.extend(sorted(stations_dir.glob("*.csv")))
        direct_file = self.data_dir / "stations.csv"
        if direct_file.is_file():
            candidates.append(direct_file)

        for csv_path in candidates:
            with csv_path.open("r", encoding="utf-8-sig", newline="") as f:
                reader = csv.DictReader(f)
                for row in reader:
                    raw_code = (row.get("code") or row.get("station_id") or "").strip()
                    if not raw_code:
                        continue
                    try:
                        code = int(raw_code)
                        lat = float((row.get("latitude") or row.get("lat") or "0").strip())
                        lon = float((row.get("longitude") or row.get("lon") or "0").strip())
                    except ValueError:
                        continue

                    raw_lines = (row.get("line_code") or "").strip()
                    line_codes: list[int] = []
                    for part in raw_lines.split("|"):
                        part = part.strip()
                        if part.isdigit():
                            line_codes.append(int(part))

                    self.stations[code] = Station(
                        code=code,
                        name=(row.get("name") or "").strip(),
                        name_en=(row.get("name_en") or "").strip(),
                        latitude=lat,
                        longitude=lon,
                        line_codes=tuple(line_codes),
                        data_source=(row.get("data_source") or "").strip(),
                    )

    def _load_line_stops(self) -> None:
        path = self.data_dir / "line-stops.csv"
        if not path.is_file():
            return
        buckets: dict[int, list[tuple[int, int]]] = {}
        with path.open("r", encoding="utf-8-sig", newline="") as f:
            reader = csv.DictReader(f)
            for row in reader:
                try:
                    line_code = int((row.get("line_code") or row.get("route_id") or "").strip())
                    station_code = int((row.get("code") or row.get("station_id") or "").strip())
                    seq = int((row.get("sequence") or "0").strip())
                except ValueError:
                    continue
                buckets.setdefault(line_code, []).append((seq, station_code))

        for line_code, pairs in buckets.items():
            pairs.sort(key=lambda item: item[0])
            self.route_stops[line_code] = pairs

    def _load_lines(self) -> None:
        path = self.data_dir / "lines.csv"
        if not path.is_file():
            path = self.data_dir / "routes.csv"
        if not path.is_file():
            return

        with path.open("r", encoding="utf-8-sig", newline="") as f:
            reader = csv.DictReader(f)
            for row in reader:
                raw_code = (row.get("code") or row.get("route_id") or "").strip()
                if not raw_code:
                    continue
                try:
                    code = int(raw_code)
                except ValueError:
                    continue

                stops = self.route_stops.get(code, [])
                start_name = ""
                end_name = ""
                if stops:
                    ordered_dicts = [
                        self.stations[sid].to_dict(sequence=seq)
                        for seq, sid in stops
                        if sid in self.stations
                    ]
                    if ordered_dicts:
                        dirs = compute_route_directions(ordered_dicts)
                        start_name = dirs["outbound"]["from"]
                        end_name = dirs["outbound"]["to"]

                self.routes[code] = Route(
                    code=code,
                    name=(row.get("name") or "").strip(),
                    name_en=(row.get("name_en") or "").strip(),
                    data_source=(row.get("data_source") or "").strip(),
                    stop_count=len(stops),
                    start_station=start_name,
                    end_station=end_name,
                )

    def list_routes(self, query: str = "") -> list[dict[str, Any]]:
        """Return all routes, optionally filtered by ID, Mongolian name, English name, or endpoints."""
        q = query.strip().casefold()
        items = list(self.routes.values())
        if q:
            items = [
                r
                for r in items
                if q in str(r.code)
                or q in r.name.casefold()
                or q in r.name_en.casefold()
                or q in r.start_station.casefold()
                or q in r.end_station.casefold()
            ]
        # Natural sort by code so Ч:1, Ч:2, ... stay cleanly ordered
        items.sort(key=lambda r: (r.code, r.name))
        return [r.to_dict() for r in items]

    def get_route(self, route_id: int) -> dict[str, Any] | None:
        route = self.routes.get(route_id)
        return route.to_dict() if route else None

    def get_route_stations(self, route_id: int) -> list[dict[str, Any]]:
        """Return ordered stations with coordinates and direction tag for `route_id`."""
        pairs = self.route_stops.get(route_id, [])
        result: list[dict[str, Any]] = []
        for seq, station_id in pairs:
            st = self.stations.get(station_id)
            if st is not None:
                result.append(st.to_dict(sequence=seq))
        if result:
            dirs = compute_route_directions(result)
            t_seq = dirs["turnaround_seq"]
            for item in result:
                seq = item["sequence"]
                if seq < t_seq:
                    item["direction"] = "outbound"
                elif seq == t_seq:
                    item["direction"] = "turnaround"
                else:
                    item["direction"] = "return"
        return result

    def get_route_directions(self, route_id: int) -> dict[str, Any]:
        """Return outbound/return split metadata for `route_id`."""
        return compute_route_directions(self.get_route_stations(route_id))

    def find_nearby_stops(
        self,
        lat: float,
        lon: float,
        *,
        radius_m: float = 600.0,
        limit: int = 15,
    ) -> list[dict[str, Any]]:
        """Find stops within `radius_m` meters of (lat, lon), sorted by distance."""
        earth_r = 6_371_000.0
        p1 = math.radians(lat)
        cos_p1 = math.cos(p1)

        hits: list[tuple[float, Station]] = []
        for st in self.stations.values():
            if not st.latitude or not st.longitude:
                continue
            p2 = math.radians(st.latitude)
            dp = p2 - p1
            dl = math.radians(st.longitude - lon)
            a = math.sin(dp / 2) ** 2 + cos_p1 * math.cos(p2) * math.sin(dl / 2) ** 2
            dist = 2.0 * earth_r * math.asin(min(1.0, math.sqrt(a)))
            if dist <= radius_m:
                hits.append((dist, st))

        hits.sort(key=lambda item: item[0])
        results: list[dict[str, Any]] = []
        for dist, st in hits[:limit]:
            route_ids = sorted(self.station_routes.get(st.code, set()))
            serving_routes = []
            for rid in route_ids:
                r = self.routes.get(rid)
                if r is not None:
                    serving_routes.append(
                        {"route_id": r.code, "name": r.name, "name_en": r.name_en}
                    )
            results.append(
                {
                    "station_id": st.code,
                    "name": st.name,
                    "name_en": st.name_en,
                    "latitude": st.latitude,
                    "longitude": st.longitude,
                    "distance_m": int(round(dist)),
                    "walk_minutes": max(1, int(round(dist / 80.0))),
                    "routes": serving_routes,
                }
            )
        return results

    def stats(self) -> dict[str, int]:
        return {
            "routes": len(self.routes),
            "stations": len(self.stations),
            "route_stop_mappings": sum(len(v) for v in self.route_stops.values()),
        }
