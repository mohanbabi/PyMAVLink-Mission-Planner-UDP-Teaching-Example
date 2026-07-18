#!/usr/bin/env python3
"""
PyMAVLink + Mission Planner UDP Teaching Example
================================================

Purpose
-------
A single-file example for teaching students how Python communicates with
ArduPilot through MAVLink.

Default connection:
    udpin:0.0.0.0:14550

Typical data path:
    Autopilot <-> Mission Planner -> UDP port 14550 <-> This Python program

Mission Planner setup
---------------------
1. Connect Mission Planner to the vehicle or SITL.
2. Press Ctrl+F and open the MAVLink forwarding tool.
3. Select UDP.
4. Enter the IP address of the computer running this script.
   - Same computer: 127.0.0.1
5. Enter port: 14550
6. Enable write/control access only when command functions are required.
7. Start forwarding.
8. Run:
       python pymavlink_mission_planner_teaching.py

Install dependency:
    python -m pip install pymavlink

Safety
------
Test ARM, TAKEOFF, GOTO, RTL and LAND functions in ArduPilot SITL before
using a real vehicle. Remove propellers during initial bench testing.
"""

from __future__ import annotations

import argparse
import math
import sys
import time
from typing import Optional

from pymavlink import mavutil


DEFAULT_CONNECTION = "udpin:127.1.1.0:3000"
DEFAULT_HEARTBEAT_TIMEOUT_S = 30


def connect_vehicle(
    connection_string: str = DEFAULT_CONNECTION,
    heartbeat_timeout_s: float = DEFAULT_HEARTBEAT_TIMEOUT_S,
) -> mavutil.mavfile:
    """
    Open a MAVLink connection and wait for the vehicle heartbeat.

    Examples:
        udpin:0.0.0.0:14550
        udpout:127.0.0.1:14550
        tcp:127.0.0.1:5760
        COM13              # Windows serial example
        /dev/ttyUSB0       # Linux serial example
    """
    print(f"[CONNECT] Opening: {connection_string}")

    master = mavutil.mavlink_connection(
        connection_string,
        source_system=255,
        source_component=190,
        autoreconnect=True,
    )

    print("[CONNECT] Waiting for vehicle heartbeat...")
    heartbeat = master.wait_heartbeat(timeout=heartbeat_timeout_s)

    if heartbeat is None:
        raise TimeoutError(
            f"No heartbeat received within {heartbeat_timeout_s:.1f} seconds."
        )

    print(
        "[CONNECTED] "
        f"System ID={master.target_system}, "
        f"Component ID={master.target_component}, "
        f"Vehicle type={heartbeat.type}, "
        f"Autopilot type={heartbeat.autopilot}"
    )
    return master


def send_gcs_heartbeat(master: mavutil.mavfile) -> None:
    """Send a heartbeat that identifies this Python program as a GCS."""
    master.mav.heartbeat_send(
        mavutil.mavlink.MAV_TYPE_GCS,
        mavutil.mavlink.MAV_AUTOPILOT_INVALID,
        0,
        0,
        mavutil.mavlink.MAV_STATE_ACTIVE,
    )


def mav_result_name(result_code: int) -> str:
    """Convert a MAV_RESULT number into a readable name."""
    try:
        return mavutil.mavlink.enums["MAV_RESULT"][result_code].name
    except (KeyError, AttributeError):
        return f"UNKNOWN_RESULT_{result_code}"


def wait_command_ack(
    master: mavutil.mavfile,
    command_id: int,
    timeout_s: float = 5.0,
) -> Optional[object]:
    """
    Wait for COMMAND_ACK corresponding to a particular MAV_CMD.

    Returns the ACK message or None if no matching ACK is received.
    """
    deadline = time.monotonic() + timeout_s

    while time.monotonic() < deadline:
        remaining = max(0.0, deadline - time.monotonic())
        message = master.recv_match(
            type="COMMAND_ACK",
            blocking=True,
            timeout=min(0.5, remaining),
        )

        if message is None:
            continue

        if message.command != command_id:
            # Another command may have produced this ACK.
            continue

        print(
            f"[ACK] Command={message.command}, "
            f"Result={mav_result_name(message.result)}"
        )
        return message

    print(f"[ACK] No matching ACK for command {command_id}.")
    return None


def command_was_accepted(ack: Optional[object]) -> bool:
    """Return True for accepted or in-progress command results."""
    if ack is None:
        return False

    accepted_results = {
        mavutil.mavlink.MAV_RESULT_ACCEPTED,
        mavutil.mavlink.MAV_RESULT_IN_PROGRESS,
    }
    return ack.result in accepted_results


def request_message_interval(
    master: mavutil.mavfile,
    message_id: int,
    frequency_hz: float,
) -> None:
    """
    Ask the autopilot to transmit one MAVLink message at a chosen frequency.

    frequency_hz:
        10.0  -> ten messages per second
        1.0   -> one message per second
        0.0   -> stop the message
       -1.0   -> restore default rate
    """
    if frequency_hz > 0:
        interval_us = int(1_000_000 / frequency_hz)
    elif frequency_hz == 0:
        interval_us = -1  # MAVLink: stop this message stream
    else:
        interval_us = 0   # MAVLink: restore default interval

    master.mav.command_long_send(
        master.target_system,
        master.target_component,
        mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
        0,
        message_id,
        interval_us,
        0,
        0,
        0,
        0,
        0,
    )


def request_basic_telemetry(master: mavutil.mavfile) -> None:
    """Request common messages used in the telemetry demonstration."""
    requests = [
        (mavutil.mavlink.MAVLINK_MSG_ID_HEARTBEAT, 1),
        (mavutil.mavlink.MAVLINK_MSG_ID_GLOBAL_POSITION_INT, 5),
        (mavutil.mavlink.MAVLINK_MSG_ID_ATTITUDE, 5),
        (mavutil.mavlink.MAVLINK_MSG_ID_SYS_STATUS, 1),
        (mavutil.mavlink.MAVLINK_MSG_ID_GPS_RAW_INT, 1),
        (mavutil.mavlink.MAVLINK_MSG_ID_VFR_HUD, 2),
    ]

    for message_id, frequency_hz in requests:
        request_message_interval(master, message_id, frequency_hz)
        time.sleep(0.05)

    print("[TELEMETRY] Requested basic message intervals.")


def get_mode_name(heartbeat_message: object) -> str:
    """Decode the ArduPilot flight mode from a HEARTBEAT message."""
    try:
        return mavutil.mode_string_v10(heartbeat_message)
    except Exception:
        return f"CUSTOM_MODE_{heartbeat_message.custom_mode}"


def read_one_message(
    master: mavutil.mavfile,
    message_type: Optional[str] = None,
    timeout_s: float = 2.0,
) -> Optional[object]:
    """
    Read one MAVLink message.

    message_type examples:
        None
        "HEARTBEAT"
        "ATTITUDE"
        "GLOBAL_POSITION_INT"
    """
    message = master.recv_match(
        type=message_type,
        blocking=True,
        timeout=timeout_s,
    )

    if message is None:
        print("[RECEIVE] No message received.")
        return None

    print(f"[RECEIVE] {message.get_type()}: {message.to_dict()}")
    return message


def monitor_telemetry(
    master: mavutil.mavfile,
    duration_s: Optional[float] = None,
) -> None:
    """
    Continuously print selected telemetry.

    Press Ctrl+C to return to the menu.
    """
    print("[MONITOR] Reading telemetry. Press Ctrl+C to stop.")

    latest = {
        "mode": "UNKNOWN",
        "armed": False,
        "lat": None,
        "lon": None,
        "relative_alt_m": None,
        "heading_deg": None,
        "roll_deg": None,
        "pitch_deg": None,
        "yaw_deg": None,
        "groundspeed_m_s": None,
        "airspeed_m_s": None,
        "battery_v": None,
        "battery_percent": None,
        "gps_fix": None,
        "satellites": None,
    }

    start_time = time.monotonic()
    last_print_time = 0.0
    last_gcs_heartbeat_time = 0.0

    try:
        while duration_s is None or time.monotonic() - start_time < duration_s:
            now = time.monotonic()

            if now - last_gcs_heartbeat_time >= 1.0:
                send_gcs_heartbeat(master)
                last_gcs_heartbeat_time = now

            message = master.recv_match(blocking=True, timeout=0.2)

            if message is not None:
                message_type = message.get_type()

                if message_type == "HEARTBEAT":
                    latest["mode"] = get_mode_name(message)
                    latest["armed"] = bool(
                        message.base_mode
                        & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
                    )

                elif message_type == "GLOBAL_POSITION_INT":
                    latest["lat"] = message.lat / 1e7
                    latest["lon"] = message.lon / 1e7
                    latest["relative_alt_m"] = message.relative_alt / 1000.0
                    latest["heading_deg"] = (
                        None if message.hdg == 65535 else message.hdg / 100.0
                    )

                elif message_type == "ATTITUDE":
                    latest["roll_deg"] = math.degrees(message.roll)
                    latest["pitch_deg"] = math.degrees(message.pitch)
                    latest["yaw_deg"] = math.degrees(message.yaw)

                elif message_type == "VFR_HUD":
                    latest["groundspeed_m_s"] = message.groundspeed
                    latest["airspeed_m_s"] = message.airspeed

                elif message_type == "SYS_STATUS":
                    latest["battery_v"] = (
                        None
                        if message.voltage_battery == 65535
                        else message.voltage_battery / 1000.0
                    )
                    latest["battery_percent"] = (
                        None
                        if message.battery_remaining == -1
                        else message.battery_remaining
                    )

                elif message_type == "GPS_RAW_INT":
                    latest["gps_fix"] = message.fix_type
                    latest["satellites"] = message.satellites_visible

            if now - last_print_time >= 1.0:
                print(
                    "[DATA] "
                    f"Mode={latest['mode']} | "
                    f"Armed={latest['armed']} | "
                    f"Lat={format_optional(latest['lat'], 7)} | "
                    f"Lon={format_optional(latest['lon'], 7)} | "
                    f"RelAlt={format_optional(latest['relative_alt_m'], 1)} m | "
                    f"Heading={format_optional(latest['heading_deg'], 1)} deg | "
                    f"Roll={format_optional(latest['roll_deg'], 1)} deg | "
                    f"Pitch={format_optional(latest['pitch_deg'], 1)} deg | "
                    f"GroundSpeed={format_optional(latest['groundspeed_m_s'], 1)} m/s | "
                    f"Battery={format_optional(latest['battery_v'], 2)} V | "
                    f"Remaining={format_optional(latest['battery_percent'], 0)}% | "
                    f"GPSfix={latest['gps_fix']} | "
                    f"Sats={latest['satellites']}"
                )
                last_print_time = now

    except KeyboardInterrupt:
        print("\n[MONITOR] Stopped.")


def format_optional(value: Optional[float], decimals: int) -> str:
    """Format a number or return N/A when the value is unavailable."""
    if value is None:
        return "N/A"
    return f"{value:.{decimals}f}"


def list_available_modes(master: mavutil.mavfile) -> None:
    """Print flight modes reported by the connected ArduPilot vehicle."""
    mode_mapping = master.mode_mapping()

    if not mode_mapping:
        print("[MODE] Vehicle mode mapping is unavailable.")
        return

    print("[MODE] Available modes:")
    for mode_name, mode_id in sorted(mode_mapping.items(), key=lambda item: item[1]):
        print(f"  {mode_id:>3}: {mode_name}")


def set_flight_mode(
    master: mavutil.mavfile,
    mode_name: str,
    timeout_s: float = 10.0,
) -> bool:
    """Set an ArduPilot flight mode and confirm it through HEARTBEAT."""
    mode_name = mode_name.strip().upper()
    mode_mapping = master.mode_mapping()

    if not mode_mapping or mode_name not in mode_mapping:
        print(f"[MODE] Invalid or unavailable mode: {mode_name}")
        list_available_modes(master)
        return False

    mode_id = mode_mapping[mode_name]

    master.mav.set_mode_send(
        master.target_system,
        mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
        mode_id,
    )

    print(f"[MODE] Requested {mode_name}.")

    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        heartbeat = master.recv_match(
            type="HEARTBEAT",
            blocking=True,
            timeout=1.0,
        )

        if heartbeat is None:
            continue

        if heartbeat.custom_mode == mode_id:
            print(f"[MODE] Confirmed: {mode_name}")
            return True

    print(f"[MODE] Timed out waiting for {mode_name}.")
    return False


def arm_vehicle(
    master: mavutil.mavfile,
    timeout_s: float = 15.0,
    force: bool = False,
) -> bool:
    """
    Arm the vehicle.

    force=False uses normal ArduPilot safety checks.
    force=True uses ArduPilot's force-arm magic value and should normally
    not be used on a real vehicle.
    """
    force_code = 2989 if force else 0

    master.mav.command_long_send(
        master.target_system,
        master.target_component,
        mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
        0,
        1,
        force_code,
        0,
        0,
        0,
        0,
        0,
    )

    print("[ARM] Arm command sent.")
    ack = wait_command_ack(
        master,
        mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
        timeout_s=5.0,
    )

    if ack is not None and not command_was_accepted(ack):
        return False

    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        heartbeat = master.recv_match(
            type="HEARTBEAT",
            blocking=True,
            timeout=1.0,
        )

        if heartbeat is None:
            continue

        if heartbeat.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED:
            print("[ARM] Vehicle is armed.")
            return True

    print("[ARM] Vehicle did not report an armed state.")
    return False


def disarm_vehicle(
    master: mavutil.mavfile,
    timeout_s: float = 15.0,
    force: bool = False,
) -> bool:
    """Disarm the vehicle and confirm the state through HEARTBEAT."""
    force_code = 21196 if force else 0

    master.mav.command_long_send(
        master.target_system,
        master.target_component,
        mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
        0,
        0,
        force_code,
        0,
        0,
        0,
        0,
        0,
    )

    print("[DISARM] Disarm command sent.")
    ack = wait_command_ack(
        master,
        mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
        timeout_s=5.0,
    )

    if ack is not None and not command_was_accepted(ack):
        return False

    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        heartbeat = master.recv_match(
            type="HEARTBEAT",
            blocking=True,
            timeout=1.0,
        )

        if heartbeat is None:
            continue

        armed = bool(
            heartbeat.base_mode
            & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED
        )

        if not armed:
            print("[DISARM] Vehicle is disarmed.")
            return True

    print("[DISARM] Vehicle did not report a disarmed state.")
    return False


def takeoff(master: mavutil.mavfile, altitude_m: float) -> bool:
    """
    Send MAV_CMD_NAV_TAKEOFF.

    For ArduCopter, normally:
        1. Obtain a valid position estimate.
        2. Enter GUIDED mode.
        3. Arm.
        4. Send takeoff.
    """
    if altitude_m <= 0:
        raise ValueError("Takeoff altitude must be greater than zero.")

    master.mav.command_long_send(
        master.target_system,
        master.target_component,
        mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
        0,
        0,             # Minimum pitch; mainly used by fixed-wing vehicles
        0,
        0,
        0,
        0,             # Latitude: 0 means current position
        0,             # Longitude: 0 means current position
        altitude_m,
    )

    print(f"[TAKEOFF] Requested altitude: {altitude_m:.1f} m")
    ack = wait_command_ack(
        master,
        mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
        timeout_s=8.0,
    )
    return command_was_accepted(ack)


def guided_takeoff(master: mavutil.mavfile, altitude_m: float) -> bool:
    """Educational helper: GUIDED mode -> arm -> takeoff."""
    if not set_flight_mode(master, "GUIDED"):
        return False

    if not arm_vehicle(master):
        return False

    time.sleep(1.0)
    return takeoff(master, altitude_m)


def goto_global_position(
    master: mavutil.mavfile,
    latitude_deg: float,
    longitude_deg: float,
    relative_altitude_m: float,
) -> None:
    """
    Send a position target in GLOBAL_RELATIVE_ALT_INT coordinates.

    The vehicle should normally be in GUIDED mode.
    """
    if not -90.0 <= latitude_deg <= 90.0:
        raise ValueError("Latitude must be between -90 and 90 degrees.")

    if not -180.0 <= longitude_deg <= 180.0:
        raise ValueError("Longitude must be between -180 and 180 degrees.")

    if relative_altitude_m < 0:
        raise ValueError("Relative altitude cannot be negative.")

    # Ignore velocity, acceleration, yaw and yaw-rate.
    # Use only latitude, longitude and altitude.
    position_only_type_mask = (
        (1 << 3)
        | (1 << 4)
        | (1 << 5)
        | (1 << 6)
        | (1 << 7)
        | (1 << 8)
        | (1 << 10)
        | (1 << 11)
    )

    time_boot_ms = int(time.monotonic() * 1000) & 0xFFFFFFFF

    master.mav.set_position_target_global_int_send(
        time_boot_ms,
        master.target_system,
        master.target_component,
        mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT,
        position_only_type_mask,
        int(latitude_deg * 1e7),
        int(longitude_deg * 1e7),
        relative_altitude_m,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
        0,
    )

    print(
        "[GOTO] Position target sent: "
        f"lat={latitude_deg:.7f}, "
        f"lon={longitude_deg:.7f}, "
        f"relative_alt={relative_altitude_m:.1f} m"
    )


def return_to_launch(master: mavutil.mavfile) -> bool:
    """Set RTL mode."""
    return set_flight_mode(master, "RTL")


def land_vehicle(master: mavutil.mavfile) -> bool:
    """Set LAND mode."""
    return set_flight_mode(master, "LAND")


def show_menu() -> None:
    """Display the interactive classroom menu."""
    print(
        """
================ PyMAVLink Teaching Menu ================
1  - Monitor telemetry
2  - Read one raw MAVLink message
3  - List available flight modes
4  - Change flight mode
5  - Arm vehicle
6  - Disarm vehicle
7  - Guided takeoff
8  - GOTO latitude/longitude/altitude
9  - RTL
10 - LAND
11 - Request basic telemetry rates again
0  - Exit
=========================================================
"""
    )


def confirm_dangerous_action(required_text: str) -> bool:
    """Require an exact text confirmation before a control command."""
    entered = input(
        f"Type {required_text} to confirm, or press Enter to cancel: "
    ).strip()
    return entered == required_text


def interactive_menu(master: mavutil.mavfile) -> None:
    """Run a simple command-line teaching interface."""
    request_basic_telemetry(master)

    while True:
        show_menu()
        choice = input("Select an option: ").strip()

        try:
            if choice == "1":
                monitor_telemetry(master)

            elif choice == "2":
                message_type = input(
                    "Message type, e.g. ATTITUDE, or Enter for any: "
                ).strip().upper()
                read_one_message(
                    master,
                    message_type=message_type or None,
                    timeout_s=5.0,
                )

            elif choice == "3":
                list_available_modes(master)

            elif choice == "4":
                mode_name = input("Enter mode name, e.g. GUIDED or LOITER: ")
                set_flight_mode(master, mode_name)

            elif choice == "5":
                if confirm_dangerous_action("ARM"):
                    arm_vehicle(master)
                else:
                    print("[CANCELLED] Arm cancelled.")

            elif choice == "6":
                if confirm_dangerous_action("DISARM"):
                    disarm_vehicle(master)
                else:
                    print("[CANCELLED] Disarm cancelled.")

            elif choice == "7":
                altitude_m = float(input("Takeoff altitude in metres: "))
                if confirm_dangerous_action("TAKEOFF"):
                    guided_takeoff(master, altitude_m)
                else:
                    print("[CANCELLED] Takeoff cancelled.")

            elif choice == "8":
                latitude = float(input("Target latitude: "))
                longitude = float(input("Target longitude: "))
                altitude = float(input("Relative altitude in metres: "))

                if confirm_dangerous_action("GOTO"):
                    goto_global_position(
                        master,
                        latitude,
                        longitude,
                        altitude,
                    )
                else:
                    print("[CANCELLED] GOTO cancelled.")

            elif choice == "9":
                if confirm_dangerous_action("RTL"):
                    return_to_launch(master)
                else:
                    print("[CANCELLED] RTL cancelled.")

            elif choice == "10":
                if confirm_dangerous_action("LAND"):
                    land_vehicle(master)
                else:
                    print("[CANCELLED] LAND cancelled.")

            elif choice == "11":
                request_basic_telemetry(master)

            elif choice == "0":
                print("[EXIT] Closing program.")
                return

            else:
                print("[MENU] Invalid option.")

        except ValueError as error:
            print(f"[INPUT ERROR] {error}")

        except KeyboardInterrupt:
            print("\n[CANCELLED] Current operation stopped.")

        except Exception as error:
            print(f"[ERROR] {type(error).__name__}: {error}")


def parse_arguments() -> argparse.Namespace:
    """Read command-line arguments."""
    parser = argparse.ArgumentParser(
        description="Teaching example for PyMAVLink over Mission Planner UDP."
    )
    parser.add_argument(
        "--connect",
        default=DEFAULT_CONNECTION,
        help=(
            "MAVLink connection string. "
            f"Default: {DEFAULT_CONNECTION}"
        ),
    )
    parser.add_argument(
        "--heartbeat-timeout",
        type=float,
        default=DEFAULT_HEARTBEAT_TIMEOUT_S,
        help="Seconds to wait for the first vehicle heartbeat.",
    )
    return parser.parse_args()


def main() -> int:
    """Program entry point."""
    arguments = parse_arguments()

    try:
        master = connect_vehicle(
            connection_string=arguments.connect,
            heartbeat_timeout_s=arguments.heartbeat_timeout,
        )
        interactive_menu(master)
        return 0

    except KeyboardInterrupt:
        print("\n[EXIT] Program interrupted by user.")
        return 130

    except Exception as error:
        print(f"[FATAL] {type(error).__name__}: {error}")
        return 1


if __name__ == "__main__":
    sys.exit(main())
