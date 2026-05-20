#!/usr/bin/env python3
"""
battery_monitor_node.py
-----------------------
Reads serial data and publishes battery State-of-Charge values.

Also monitors a SAFETY line on the same serial port. When button 4 in the
SAFETY line transitions LOW -> HIGH, it triggers a trail task on the Movel.AI
RNS REST API. Three trails are triggered in succession (1 -> 2 -> 3 -> 1 ...).

Expected BATTERY line format (fields split by space or comma):
  BATTERY: <f0> <f1> <soc1> <f3> <f4> <f5> <f6> <f7> <soc2> ...
             idx0  idx1  idx2  idx3  ...                   idx8

Expected SAFETY line format (fields split by space or comma):
  SAFETY: <b0> <b1> <b2> <b3> <b4>
           idx0 idx1 idx2 idx3 idx4
  Button 4 is index 3. A value of 1 means pressed.

Publishes:
  /battery_percentage        (std_msgs/Float64)  <- soc1 (index 2)
  /robot_battery_percentage  (std_msgs/Float64)  <- soc2 (index 8)
"""

import threading
import time

import requests
import rospy
import serial
from std_msgs.msg import Float64


# ─────────────────────────────────────────────────────────────────────────────
# Parsing helpers
# ─────────────────────────────────────────────────────────────────────────────
def parse_battery_line(line: str):
    """
    Returns (soc1, soc2) as floats, or None if the line is not a valid BATTERY line.
    """
    line = line.strip()
    if not line.startswith("BATTERY:"):
        return None

    # Strip the prefix and split on whitespace / commas
    payload = line[len("BATTERY:"):].strip()
    fields = payload.replace(",", " ").split()

    if len(fields) < 9:
        rospy.logwarn("BATTERY line has too few fields (%d): %s", len(fields), line)
        return None

    try:
        soc1 = float(int(fields[2]))   # index 2
        soc2 = float(int(fields[8]))   # index 8
    except ValueError as exc:
        rospy.logwarn("Could not parse SOC values: %s  -- %s", line, exc)
        return None

    return soc1, soc2


def parse_safety_line(line: str):
    """
    Returns the value of button 4 (index 3) as an int, or None if the line is
    not a valid SAFETY line.
    """
    line = line.strip()
    if not line.startswith("SAFETY:"):
        return None

    payload = line[len("SAFETY:"):].strip()
    fields = payload.replace(",", " ").split()

    if len(fields) < 5:
        rospy.logwarn("SAFETY line has too few fields (%d): %s", len(fields), line)
        return None

    try:
        btn4 = int(fields[3])   # index 3 == fourth button
    except ValueError as exc:
        rospy.logwarn("Could not parse SAFETY button value: %s  -- %s", line, exc)
        return None

    return btn4


# ─────────────────────────────────────────────────────────────────────────────
# Trail trigger: handles RNS auth, current map id, trail cycling, REST calls
# ─────────────────────────────────────────────────────────────────────────────
class TrailTrigger:
    """
    Encapsulates everything needed to fire a trail task on the RNS REST API
    when the safety button is pressed.
    """

    HTTP_TIMEOUT = 5.0   # seconds, applied to every requests call

    def __init__(self):
        # ── Config from ROS params ──────────────────────────────────────────
        self.base_url = rospy.get_param(
            "~rns_base_url", "http://localhost:8000/api/v1"
        ).rstrip("/")
        self.username = rospy.get_param("~rns_username", "admin")
        self.password = rospy.get_param("~rns_password", "admin")

        # Trail ids — set the real trail _id values via the ~trail_ids ROS param
        # in the launch file. Order = trigger sequence.
        self.trail_ids = rospy.get_param(
            "~trail_ids",
            ["TRAIL_ID_1", "TRAIL_ID_2", "TRAIL_ID_3"],
        )

        self.cooldown_sec = float(rospy.get_param("~trigger_cooldown_sec", 0.5))
        self.linear_velocity = float(rospy.get_param("~rns_linear_velocity", 0.7))
        self.angular_velocity = float(rospy.get_param("~rns_angular_velocity", 0.3))
        self.start_at_nearest_point = bool(
            rospy.get_param("~rns_start_at_nearest_point", True)
        )

        # ── Internal state ──────────────────────────────────────────────────
        self.token = None
        self.current_map_id = None
        self.cycle_index = 0               # always starts at trail 1 after boot
        self.last_trigger_time = 0.0
        self._lock = threading.Lock()      # prevents overlapping REST calls

        if not self.trail_ids:
            rospy.logerr(
                "trail_trigger: no trail ids configured (~trail_ids is empty); "
                "button presses will be ignored"
            )

        # Try to authenticate and fetch the current map id at startup.
        # If RNS is unreachable we DON'T crash — battery monitoring must keep
        # working. Token/map are lazily fetched again on the first button press.
        try:
            self._authenticate()
            self._refresh_map_id()
            rospy.loginfo(
                "trail_trigger: ready (base_url=%s, map=%s, %d trail(s))",
                self.base_url, self.current_map_id, len(self.trail_ids),
            )
        except Exception as exc:  # noqa: BLE001 - keep node alive regardless
            rospy.logwarn(
                "trail_trigger: startup init failed (%s); will retry on first "
                "button press", exc,
            )

    # ── REST helpers ────────────────────────────────────────────────────────
    def _authenticate(self):
        """Fetch a fresh token from POST /user/token and cache it."""
        url = self.base_url + "/user/token"
        resp = requests.post(
            url,
            json={"username": self.username, "password": self.password},
            timeout=self.HTTP_TIMEOUT,
        )
        if resp.status_code != 200:
            raise RuntimeError(
                "auth failed (HTTP %d): %s" % (resp.status_code, resp.text)
            )
        token = resp.json().get("token")
        if not token:
            raise RuntimeError("auth response did not contain a token")
        self.token = token
        rospy.loginfo("trail_trigger: authenticated, token acquired")

    def _refresh_map_id(self):
        """Fetch the current map id from GET /bot/details."""
        url = self.base_url + "/bot/details"
        resp = requests.get(
            url,
            headers={"authorization": self.token},
            timeout=self.HTTP_TIMEOUT,
        )
        if resp.status_code != 200:
            raise RuntimeError(
                "GET /bot/details failed (HTTP %d)" % resp.status_code
            )
        map_id = resp.json().get("currentMapId")
        if not map_id:
            raise RuntimeError("/bot/details response had no currentMapId")
        self.current_map_id = map_id

    def _post_run_now(self, trail_id, map_id):
        """
        POST /trail/run_now with the full InputQueue body.
        Returns the requests.Response object.
        """
        url = self.base_url + "/trail/run_now"
        body = {
            "taskId": trail_id,
            "toMapId": map_id,
            "velocity": {
                "linear_velocity": self.linear_velocity,
                "angular_velocity": self.angular_velocity,
            },
            "startAtNearestPoint": self.start_at_nearest_point,
        }
        return requests.post(
            url,
            json=body,
            headers={"authorization": self.token},
            timeout=self.HTTP_TIMEOUT,
        )

    # ── Public entry point ──────────────────────────────────────────────────
    def fire(self):
        """
        Called on a rising edge of the safety button. Non-blocking: the actual
        REST work runs in a background daemon thread so the serial reader is
        never stalled.
        """
        if not self.trail_ids:
            rospy.logwarn("trail_trigger: button pressed but no trails configured")
            return

        # Cooldown / debounce guard
        now = time.monotonic()
        if (now - self.last_trigger_time) < self.cooldown_sec:
            remaining = self.cooldown_sec - (now - self.last_trigger_time)
            rospy.logdebug(
                "trail_trigger: button press ignored (cooldown active, %.0fms left)",
                remaining * 1000.0,
            )
            return
        self.last_trigger_time = now

        # Drop the press if a previous REST call is still in flight
        if not self._lock.acquire(blocking=False):
            rospy.logwarn(
                "trail_trigger: previous request still in flight, dropping this press"
            )
            return

        worker = threading.Thread(target=self._do_fire, daemon=True)
        worker.start()

    # ── Background worker ───────────────────────────────────────────────────
    def _do_fire(self):
        """Runs in a background thread. Performs the actual REST trigger."""
        try:
            # Lazily authenticate if startup init failed earlier.
            if self.token is None:
                self._authenticate()

            # Refresh the map id so we stay correct if the map was changed.
            # On failure, fall back to whatever we already have cached.
            try:
                self._refresh_map_id()
            except Exception as exc:  # noqa: BLE001
                rospy.logwarn(
                    "trail_trigger: could not refresh map id (%s); using cached "
                    "value %s", exc, self.current_map_id,
                )

            if not self.current_map_id:
                rospy.logerr(
                    "trail_trigger: no map id available, cannot fire trail"
                )
                return

            trail_id = self.trail_ids[self.cycle_index]
            human_num = self.cycle_index + 1

            rospy.loginfo(
                "trail_trigger: button 4 pressed -> firing trail #%d (id=%s) on map=%s",
                human_num, trail_id, self.current_map_id,
            )

            resp = self._post_run_now(trail_id, self.current_map_id)

            # Token expired -> re-auth once and retry.
            if resp.status_code == 401:
                rospy.logwarn(
                    "trail_trigger: token rejected (401), re-authenticating"
                )
                self._authenticate()
                resp = self._post_run_now(trail_id, self.current_map_id)

            if resp.status_code == 200:
                rospy.loginfo(
                    "trail_trigger: trail #%d started successfully (HTTP 200)",
                    human_num,
                )
                # Only advance the cycle on success.
                self.cycle_index = (self.cycle_index + 1) % len(self.trail_ids)
            elif resp.status_code == 409:
                rospy.logwarn(
                    "trail_trigger: trail #%d failed (HTTP 409) -- bot may be "
                    "busy; will retry same trail on next press", human_num,
                )
            elif resp.status_code == 404:
                rospy.logerr(
                    "trail_trigger: trail #%d failed (HTTP 404) -- trail id '%s' "
                    "not found; check ~trail_ids config", human_num, trail_id,
                )
            else:
                rospy.logwarn(
                    "trail_trigger: trail #%d failed (HTTP %d): %s",
                    human_num, resp.status_code, resp.text,
                )

        except requests.exceptions.RequestException as exc:
            rospy.logwarn("trail_trigger: REST request error: %s", exc)
        except Exception as exc:  # noqa: BLE001
            rospy.logwarn("trail_trigger: unexpected error during trigger: %s", exc)
        finally:
            self._lock.release()


# ─────────────────────────────────────────────────────────────────────────────
# Main
# ─────────────────────────────────────────────────────────────────────────────
def main():
    rospy.init_node("battery_monitor", anonymous=False)

    # ── ROS parameters ──────────────────────────────────────────────────────
    port      = rospy.get_param("~serial_port", "/dev/ttyACM0")
    baud_rate = int(rospy.get_param("~baud_rate", 115200))
    # ────────────────────────────────────────────────────────────────────────

    pub_soc1 = rospy.Publisher("/battery_percentage",       Float64, queue_size=10)
    pub_soc2 = rospy.Publisher("/robot_battery_percentage", Float64, queue_size=10)

    # Safety-button -> trail trigger handler
    trail_trigger = TrailTrigger()

    # Rising-edge detection state for safety button 4.
    # None until we've seen at least one LOW reading -- this prevents a button
    # that is already HIGH at boot from firing a spurious trigger.
    prev_btn4 = None

    rospy.loginfo("battery_monitor: opening %s @ %d baud", port, baud_rate)

    ser = None
    while not rospy.is_shutdown():
        # ── (Re-)open serial port ────────────────────────────────────────────
        if ser is None or not ser.is_open:
            try:
                ser = serial.Serial(port, baud_rate, timeout=1.0)
                rospy.loginfo("battery_monitor: serial port opened: %s", port)
            except serial.SerialException as exc:
                rospy.logwarn("battery_monitor: cannot open %s: %s  (retrying in 2 s)", port, exc)
                rospy.sleep(2.0)
                continue

        # ── Read one line ────────────────────────────────────────────────────
        try:
            raw = ser.readline()
        except serial.SerialException as exc:
            rospy.logwarn("battery_monitor: read error: %s", exc)
            try:
                ser.close()
            except Exception:
                pass
            ser = None
            rospy.sleep(0.5)
            continue

        if not raw:
            # Timeout — no data received within the timeout window
            continue

        try:
            line = raw.decode("utf-8", errors="replace")
        except Exception as exc:
            rospy.logwarn("battery_monitor: decode error: %s", exc)
            continue

        # ── Try BATTERY line first ───────────────────────────────────────────
        result = parse_battery_line(line)
        if result is not None:
            soc1, soc2 = result
            pub_soc1.publish(Float64(data=soc1))
            pub_soc2.publish(Float64(data=soc2))
            rospy.logdebug("battery_monitor: soc1=%.0f%%  soc2=%.0f%%", soc1, soc2)
            continue

        # ── Then try SAFETY line ─────────────────────────────────────────────
        btn4 = parse_safety_line(line)
        if btn4 is not None:
            # Rising-edge detection: trigger only on LOW -> HIGH.
            if prev_btn4 == 0 and btn4 == 1:
                trail_trigger.fire()
            prev_btn4 = btn4
            continue

        # Not a BATTERY or SAFETY line — silently ignore.

    if ser and ser.is_open:
        ser.close()


if __name__ == "__main__":
    try:
        main()
    except rospy.ROSInterruptException:
        pass