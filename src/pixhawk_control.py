from __future__ import annotations

import math
import time
from dataclasses import dataclass
from typing import Optional

from pymavlink import mavutil


@dataclass
class GlobalPosition:
    lat_deg: float
    lon_deg: float
    alt_m: float
    heading_deg: float


class PixhawkController:
    def __init__(self, connection: str) -> None:
        self.master = mavutil.mavlink_connection(connection)
        self.master.wait_heartbeat(timeout=30)

    def set_mode(self, mode: str) -> None:
        mode_id = self.master.mode_mapping()[mode]
        self.master.set_mode(mode_id)

    def arm(self) -> None:
        self.master.arducopter_arm()

    def get_global_position(self, timeout_s: float = 2.0) -> Optional[GlobalPosition]:
        deadline = time.time() + timeout_s
        while time.time() < deadline:
            msg = self.master.recv_match(
                type=["GLOBAL_POSITION_INT", "VFR_HUD"], blocking=True, timeout=0.5
            )
            if msg is None:
                continue

            if msg.get_type() == "GLOBAL_POSITION_INT":
                lat = msg.lat / 1e7
                lon = msg.lon / 1e7
                alt = msg.relative_alt / 1000.0
                hdg = msg.hdg / 100.0 if msg.hdg != 65535 else 0.0
                return GlobalPosition(lat_deg=lat, lon_deg=lon, alt_m=alt, heading_deg=hdg)

        return None

    def send_guided_waypoint(self, lat_deg: float, lon_deg: float, alt_m: float) -> None:
        self.master.mav.mission_item_int_send(
            self.master.target_system,
            self.master.target_component,
            0,
            mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
            mavutil.mavlink.MAV_CMD_NAV_WAYPOINT,
            2,
            1,
            0,
            0,
            0,
            0,
            int(lat_deg * 1e7),
            int(lon_deg * 1e7),
            alt_m,
        )


def offset_latlon(
    lat_deg: float,
    lon_deg: float,
    north_m: float,
    east_m: float,
) -> tuple[float, float]:
    """Metre cinsinden N/E ofseti WGS84 lat/lon'a çevirir."""
    dlat = north_m / 111320.0
    dlon = east_m / (111320.0 * math.cos(math.radians(lat_deg)))
    return lat_deg + dlat, lon_deg + dlon


def make_avoidance_waypoint(
    position: GlobalPosition,
    lateral_direction: int,
    forward_m: float = 80.0,
    lateral_m: float = 45.0,
) -> tuple[float, float, float]:
    """
    Sabit kanat için basit kaçınma noktası:
      - Uçağın heading yönünde ileri
      - Engel tarafının tersine yanal kayma
    """
    hdg_rad = math.radians(position.heading_deg)

    north_fwd = forward_m * math.cos(hdg_rad)
    east_fwd = forward_m * math.sin(hdg_rad)

    # sola(-1) / sağa(+1) yanal vektör
    side_rad = hdg_rad + (math.pi / 2.0) * lateral_direction
    north_side = lateral_m * math.cos(side_rad)
    east_side = lateral_m * math.sin(side_rad)

    target_lat, target_lon = offset_latlon(
        position.lat_deg,
        position.lon_deg,
        north_m=north_fwd + north_side,
        east_m=east_fwd + east_side,
    )
    return target_lat, target_lon, position.alt_m
