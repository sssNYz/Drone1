#!/usr/bin/env python3
"""Drone simulation script that can run standalone with ordered waypoints,
or publish telemetry and accept move commands via MQTT."""

import argparse
import json
import logging
import math
import random
import time
from datetime import datetime
from typing import Dict, Optional, Tuple

try:
    import paho.mqtt.client as mqtt  # optional, not required in --no-mqtt mode
except Exception:  # pragma: no cover - tolerate missing paho when not using MQTT
    mqtt = None  # type: ignore

# -----------------------------------------------------------------------------
# Configuration (adjust as needed)
# -----------------------------------------------------------------------------
MQTT_HOST = "localhost"
MQTT_PORT = 1883
MQTT_KEEPALIVE = 60

DRONE_ID = "drone1"
BASE_TOPIC = f"army/{DRONE_ID}"
STATE_TOPIC = BASE_TOPIC
MOVE_TOPIC = f"{BASE_TOPIC}/move/lat/long"
WAYPOINTS_TOPIC = f"{BASE_TOPIC}/move/waypoints"

START_LAT = 13.736717
START_LON = 100.523186
START_ALT = 50.0

DEFAULT_SPEED_M_S = 5.0
TICK_INTERVAL = 0.5  # seconds

SIGNAL_LOSS_PROB = 0.01
BATTERY_DRAIN_PER_SEC = 0.05  # percentage points per second
BATTERY_SPEED_COEFF = 0.005  # extra drain per (m/s * second)
LOW_BATTERY_THRESHOLD = 10.0

EARTH_RADIUS_M = 6_371_000.0


# -----------------------------------------------------------------------------
# CLI handling
# -----------------------------------------------------------------------------
def parse_cli_args() -> argparse.Namespace:
    """Parse CLI arguments so users can override configuration without editing code."""
    parser = argparse.ArgumentParser(description="Simulate drone telemetry. Supports local waypoint execution and MQTT mode.")
    parser.add_argument("--mqtt-host", default=MQTT_HOST, help="MQTT broker host.")
    parser.add_argument(
        "--mqtt-port", type=int, default=MQTT_PORT, help="MQTT broker port (default 1883)."
    )
    parser.add_argument(
        "--mqtt-keepalive",
        type=int,
        default=MQTT_KEEPALIVE,
        help="Keepalive value for MQTT connection.",
    )
    parser.add_argument("--start-lat", type=float, default=START_LAT, help="Starting latitude.")
    parser.add_argument("--start-lon", type=float, default=START_LON, help="Starting longitude.")
    parser.add_argument("--start-alt", type=float, default=START_ALT, help="Starting altitude.")
    parser.add_argument(
        "--default-speed",
        type=float,
        default=DEFAULT_SPEED_M_S,
        help="Default speed in meters per second.",
    )
    parser.add_argument(
        "--tick-interval",
        type=float,
        default=TICK_INTERVAL,
        help="Seconds between simulation ticks.",
    )
    # Local, non-MQTT waypoint execution
    parser.add_argument(
        "--no-mqtt",
        action="store_true",
        default=False,
        help="Do not use MQTT (print telemetry to stdout).",
    )
    parser.add_argument(
        "--mqtt",
        action="store_true",
        default=False,
        help="Enable MQTT mode (overrides --no-mqtt if set).",
    )
    parser.add_argument(
        "--waypoint",
        action="append",
        help="Waypoint 'lat,lon[,speed_m_s]'. Repeat flag to add more. Executed in order.",
    )
    parser.add_argument(
        "--waypoints-file",
        help="Path to JSON file with {'waypoints': [{lat,lon,speed_m_s?}, ...]}.",
    )
    parser.add_argument(
        "--signal-loss-prob",
        type=float,
        default=SIGNAL_LOSS_PROB,
        help="Chance of signal drop per tick (0-1).",
    )
    parser.add_argument(
        "--battery-drain-per-sec",
        type=float,
        default=BATTERY_DRAIN_PER_SEC,
        help="Battery drain per second.",
    )
    parser.add_argument(
        "--battery-speed-coeff",
        type=float,
        default=BATTERY_SPEED_COEFF,
        help="Extra battery drain per (m/s * s).",
    )
    parser.add_argument(
        "--low-battery-threshold",
        type=float,
        default=LOW_BATTERY_THRESHOLD,
        help="Low battery percentage threshold.",
    )
    return parser.parse_args()


def apply_cli_overrides(args: argparse.Namespace) -> None:
    """Update module-level configuration to reflect CLI overrides."""
    global MQTT_HOST, MQTT_PORT, MQTT_KEEPALIVE
    global START_LAT, START_LON, START_ALT
    global DEFAULT_SPEED_M_S, TICK_INTERVAL
    global SIGNAL_LOSS_PROB, BATTERY_DRAIN_PER_SEC, BATTERY_SPEED_COEFF
    global LOW_BATTERY_THRESHOLD

    MQTT_HOST = args.mqtt_host
    MQTT_PORT = args.mqtt_port
    MQTT_KEEPALIVE = args.mqtt_keepalive
    START_LAT = args.start_lat
    START_LON = args.start_lon
    START_ALT = args.start_alt
    DEFAULT_SPEED_M_S = args.default_speed
    TICK_INTERVAL = args.tick_interval
    SIGNAL_LOSS_PROB = clamp(args.signal_loss_prob, 0.0, 1.0)
    BATTERY_DRAIN_PER_SEC = args.battery_drain_per_sec
    BATTERY_SPEED_COEFF = args.battery_speed_coeff
    LOW_BATTERY_THRESHOLD = args.low_battery_threshold


# -----------------------------------------------------------------------------
# Helper utilities
# -----------------------------------------------------------------------------
def iso_utc_now() -> str:
    """Return the current UTC time in ISO-8601 format with a Z suffix."""
    return datetime.utcnow().isoformat(timespec="seconds") + "Z"


def clamp(value: float, min_value: float, max_value: float) -> float:
    """Clamp a numeric value between min_value and max_value."""
    return max(min_value, min(max_value, value))


def haversine_distance_and_bearing(
    lat1: float, lon1: float, lat2: float, lon2: float
) -> Tuple[float, float]:
    """Compute great-circle distance in meters and initial bearing in degrees."""
    if lat1 == lat2 and lon1 == lon2:
        return 0.0, 0.0

    phi1 = math.radians(lat1)
    phi2 = math.radians(lat2)
    dphi = math.radians(lat2 - lat1)
    dlambda = math.radians(lon2 - lon1)

    a = math.sin(dphi / 2) ** 2 + math.cos(phi1) * math.cos(phi2) * math.sin(dlambda / 2) ** 2
    c = 2 * math.atan2(math.sqrt(a), math.sqrt(1 - a))
    distance = EARTH_RADIUS_M * c

    y = math.sin(dlambda) * math.cos(phi2)
    x = math.cos(phi1) * math.sin(phi2) - math.sin(phi1) * math.cos(phi2) * math.cos(dlambda)
    bearing = (math.degrees(math.atan2(y, x)) + 360.0) % 360.0

    return distance, bearing


def move_point(lat: float, lon: float, bearing_deg: float, distance_m: float) -> Tuple[float, float]:
    """Move a point from (lat, lon) along bearing by distance on Earth's surface."""
    phi = math.radians(lat)
    lambda_ = math.radians(lon)
    theta = math.radians(bearing_deg)
    delta = distance_m / EARTH_RADIUS_M

    new_phi = math.asin(
        math.sin(phi) * math.cos(delta) + math.cos(phi) * math.sin(delta) * math.cos(theta)
    )
    new_lambda = lambda_ + math.atan2(
        math.sin(theta) * math.sin(delta) * math.cos(phi),
        math.cos(delta) - math.sin(phi) * math.sin(new_phi),
    )

    return math.degrees(new_phi), (math.degrees(new_lambda) + 540.0) % 360.0 - 180.0


# -----------------------------------------------------------------------------
# Drone state management
# -----------------------------------------------------------------------------
def create_initial_state() -> Dict[str, Optional[float]]:
    """Initialize the drone state dictionary."""
    now = time.time()
    return {
        "drone_id": DRONE_ID,
        "lat": START_LAT,
        "lon": START_LON,
        "alt_m": START_ALT,
        "speed_m_s": DEFAULT_SPEED_M_S,
        "heading_deg": 0.0,
        "battery_pct": 100.0,
        "signal_ok": True,
        "signal_loss_prob": SIGNAL_LOSS_PROB,
        "target_lat": None,
        "target_lon": None,
        # queue of upcoming waypoints: list of dicts {lat, lon, speed_m_s?}
        "waypoints": [],
        "last_update_ts": now,
    }


def update_position(state: Dict[str, Optional[float]], dt: float) -> None:
    """Move the drone toward its target based on elapsed time."""
    if dt <= 0 or state["battery_pct"] <= 0:
        return

    target_lat = state["target_lat"]
    target_lon = state["target_lon"]
    # If no active target, try to pull the next from the queue
    if target_lat is None or target_lon is None:
        _advance_to_next_waypoint(state)
        target_lat = state["target_lat"]
        target_lon = state["target_lon"]
        if target_lat is None or target_lon is None:
            return

    distance, bearing = haversine_distance_and_bearing(state["lat"], state["lon"], target_lat, target_lon)
    distance_step = max(0.0, state["speed_m_s"]) * dt

    if distance <= 1e-3 or distance_step >= distance:
        state["lat"] = target_lat
        state["lon"] = target_lon
        state["heading_deg"] = bearing
        state["target_lat"] = None
        state["target_lon"] = None
        logging.info("Arrived at target (%.6f, %.6f)", state["lat"], state["lon"])
        # Proceed to next waypoint automatically, if any
        _advance_to_next_waypoint(state)
        return

    new_lat, new_lon = move_point(state["lat"], state["lon"], bearing, distance_step)
    state["lat"] = new_lat
    state["lon"] = new_lon
    state["heading_deg"] = bearing


def update_battery(state: Dict[str, Optional[float]], dt: float) -> None:
    """Keep battery at 100% - battery never drains."""
    state["battery_pct"] = 100.0


def update_signal(state: Dict[str, Optional[float]]) -> None:
    """Simulate signal strength with random loss."""
    chance = random.random()
    state["signal_ok"] = chance >= state["signal_loss_prob"]


def publish_state(client: mqtt.Client, state: Dict[str, Optional[float]]) -> None:
    """Publish or print the current drone state, depending on mode."""
    payload = {
        "droneId": state["drone_id"],
        "lat": state["lat"],
        "lon": state["lon"],
        "alt_m": state["alt_m"],
        "speed_m_s": state["speed_m_s"],
        "heading_deg": state["heading_deg"],
        "battery_pct": state["battery_pct"],
        "signal_ok": state["signal_ok"],
        "signal_loss_prob": state["signal_loss_prob"],
        "ts": iso_utc_now(),
    }
    if state["battery_pct"] <= LOW_BATTERY_THRESHOLD:
        payload["low_battery"] = True
    if client is None:
        print(json.dumps(payload))
    else:
        client.publish(STATE_TOPIC, json.dumps(payload), qos=1)


def _advance_to_next_waypoint(state: Dict[str, Optional[float]]) -> None:
    """Pop and set the next waypoint as the active target, if available."""
    queue = state.get("waypoints") or []
    if not queue:
        return
    wp = queue.pop(0)
    try:
        lat = float(wp.get("lat"))
        lon = float(wp.get("lon"))
    except Exception:
        logging.warning("Skipping invalid waypoint: %s", wp)
        return _advance_to_next_waypoint(state)

    state["target_lat"] = lat
    state["target_lon"] = lon
    # Optional per-waypoint speed override
    spd = wp.get("speed_m_s")
    if spd is not None:
        try:
            state["speed_m_s"] = max(0.0, float(spd))
        except Exception:
            logging.warning("Invalid waypoint speed; keeping previous speed.")
    _, bearing = haversine_distance_and_bearing(state["lat"], state["lon"], lat, lon)
    state["heading_deg"] = bearing
    logging.info(
        "Proceeding to waypoint (%.6f, %.6f) at %.2f m/s",
        state["target_lat"],
        state["target_lon"],
        state["speed_m_s"],
    )


# -----------------------------------------------------------------------------
# MQTT callbacks
# -----------------------------------------------------------------------------
def on_connect(client: mqtt.Client, userdata: Dict[str, Optional[float]], flags, rc) -> None:
    """Handle MQTT connection events and subscribe to command topics."""
    if rc == 0:
        logging.info("Connected to MQTT broker at %s:%s", MQTT_HOST, MQTT_PORT)
    else:
        logging.error("MQTT connection failed with code: %s", rc)
    client.subscribe(MOVE_TOPIC, qos=1)
    client.subscribe(WAYPOINTS_TOPIC, qos=1)


def on_message(client: mqtt.Client, userdata: Dict[str, Optional[float]], msg: mqtt.MQTTMessage) -> None:
    """Process incoming MQTT messages for movement commands (single or batch waypoints)."""
    if msg.topic not in (MOVE_TOPIC, WAYPOINTS_TOPIC):
        return
    try:
        command = json.loads(msg.payload.decode("utf-8"))
    except json.JSONDecodeError:
        logging.warning("Invalid JSON payload for move command: %s", msg.payload)
        return
    # Batch waypoints handling: { "waypoints": [ {lat, lon, speed_m_s?}, ... ], "replace": bool }
    if isinstance(command, dict) and "waypoints" in command:
        replace = bool(command.get("replace", False))
        wps = command.get("waypoints")
        if not isinstance(wps, list):
            logging.warning("'waypoints' must be a list: %s", command)
            return
        if replace:
            userdata["waypoints"] = []
            userdata["target_lat"] = None
            userdata["target_lon"] = None
        # append validated waypoints
        valid_wps = []
        for w in wps:
            if not isinstance(w, dict):
                continue
            if "lat" in w and "lon" in w:
                valid_wps.append({
                    "lat": w["lat"],
                    "lon": w["lon"],
                    **({"speed_m_s": w["speed_m_s"]} if "speed_m_s" in w else {}),
                })
        if not valid_wps:
            logging.warning("No valid waypoints provided: %s", command)
            return
        userdata["waypoints"].extend(valid_wps)
        logging.info("Enqueued %d waypoint(s). Queue size: %d", len(valid_wps), len(userdata["waypoints"]))
        # If idle, immediately start towards the first
        if userdata.get("target_lat") is None or userdata.get("target_lon") is None:
            _advance_to_next_waypoint(userdata)
        return

    # Single-move command: { "lat": ..., "lon": ..., "speed_m_s"?: ... }
    lat = command.get("lat")
    lon = command.get("lon")
    if lat is None or lon is None:
        logging.warning("Move command missing lat/lon: %s", command)
        return

    # Interpret single move as immediate target and clear current queue
    userdata["waypoints"] = []
    userdata["target_lat"] = float(lat)
    userdata["target_lon"] = float(lon)
    distance, bearing = haversine_distance_and_bearing(
        userdata["lat"], userdata["lon"], userdata["target_lat"], userdata["target_lon"]
    )
    userdata["heading_deg"] = bearing

    if "speed_m_s" in command:
        try:
            userdata["speed_m_s"] = max(0.0, float(command["speed_m_s"]))
        except (TypeError, ValueError):
            logging.warning("Invalid speed in move command, keeping previous speed.")

    logging.info(
        "Moving toward (%.6f, %.6f) at %.2f m/s (distance %.1f m, heading %.1f°)",
        userdata["target_lat"],
        userdata["target_lon"],
        userdata["speed_m_s"],
        distance,
        bearing,
    )


# -----------------------------------------------------------------------------
# Main loop
# -----------------------------------------------------------------------------
def build_mqtt_client(state: Dict[str, Optional[float]]):
    """Configure and return an MQTT client instance."""
    if mqtt is None:
        raise RuntimeError("paho-mqtt not available; run without MQTT using --no-mqtt")
    client = mqtt.Client(client_id=f"{DRONE_ID}_sim")
    client.user_data_set(state)
    client.on_connect = on_connect
    client.on_message = on_message
    client.connect(MQTT_HOST, MQTT_PORT, MQTT_KEEPALIVE)
    client.loop_start()
    return client


def _parse_waypoints_from_args(args: argparse.Namespace):
    wps = []
    # From file
    if args.waypoints_file:
        try:
            with open(args.waypoints_file, "r", encoding="utf-8") as fh:
                data = json.load(fh)
            seq = data.get("waypoints") if isinstance(data, dict) else data
            if isinstance(seq, list):
                for w in seq:
                    if not isinstance(w, dict):
                        continue
                    if "lat" in w and "lon" in w:
                        item = {"lat": float(w["lat"]), "lon": float(w["lon"])}
                        if "speed_m_s" in w:
                            item["speed_m_s"] = float(w["speed_m_s"])
                        wps.append(item)
        except Exception as e:
            logging.error("Failed to read waypoints file: %s", e)
    # From repeated flags
    if args.waypoint:
        for spec in args.waypoint:
            try:
                parts = [p.strip() for p in spec.split(",") if p.strip()]
                if len(parts) < 2:
                    continue
                lat = float(parts[0])
                lon = float(parts[1])
                item = {"lat": lat, "lon": lon}
                if len(parts) >= 3:
                    item["speed_m_s"] = float(parts[2])
                wps.append(item)
            except Exception:
                logging.warning("Skipping invalid --waypoint: %s", spec)
    return wps


def main() -> None:
    """Entrypoint for the drone simulator."""
    args = parse_cli_args()
    apply_cli_overrides(args)

    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s [%(levelname)s] %(message)s",
    )

    state = create_initial_state()
    # Seed waypoints from CLI for local execution
    cli_wps = _parse_waypoints_from_args(args)
    if cli_wps:
        state["waypoints"].extend(cli_wps)
    # Decide mode
    if args.mqtt:
        args.no_mqtt = False
    client = None
    if not args.no_mqtt:
        try:
            client = build_mqtt_client(state)
            logging.info("MQTT mode enabled: publishing to %s", STATE_TOPIC)
        except Exception as e:
            logging.warning("MQTT unavailable (%s). Falling back to local output.", e)
            client = None

    try:
        while True:
            now = time.time()
            dt = now - state["last_update_ts"]
            if dt <= 0:
                dt = TICK_INTERVAL

            update_position(state, dt)
            update_battery(state, dt)
            update_signal(state)
            state["last_update_ts"] = now
            publish_state(client, state)

            time.sleep(TICK_INTERVAL)
    except KeyboardInterrupt:
        logging.info("Simulation interrupted by user.")
    finally:
        if client is not None:
            client.loop_stop()
            client.disconnect()
            logging.info("MQTT client disconnected. Simulator stopped.")


if __name__ == "__main__":
    main()
