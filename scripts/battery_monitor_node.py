#!/usr/bin/env python3
"""
battery_monitor_node.py
-----------------------
Reads serial data and publishes battery State-of-Charge values.

Expected line format (fields split by space or comma):
  BATTERY: <f0> <f1> <soc1> <f3> <f4> <f5> <f6> <f7> <soc2> ...
             idx0  idx1  idx2  idx3  ...                   idx8

Publishes:
  /battery_percentage        (std_msgs/Float64)  <- soc1 (index 2)
  /robot_battery_percentage  (std_msgs/Float64)  <- soc2 (index 8)
"""

import rospy
import serial
from std_msgs.msg import Float64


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


def main():
    rospy.init_node("battery_monitor", anonymous=False)

    # ── ROS parameters ──────────────────────────────────────────────────────
    port      = rospy.get_param("~serial_port", "/dev/ttyACM0")
    baud_rate = int(rospy.get_param("~baud_rate", 115200))
    # ────────────────────────────────────────────────────────────────────────

    pub_soc1 = rospy.Publisher("/battery_percentage",       Float64, queue_size=10)
    pub_soc2 = rospy.Publisher("/robot_battery_percentage", Float64, queue_size=10)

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

        result = parse_battery_line(line)
        if result is None:
            # Not a BATTERY line — silently ignore
            continue

        soc1, soc2 = result
        pub_soc1.publish(Float64(data=soc1))
        pub_soc2.publish(Float64(data=soc2))
        rospy.logdebug("battery_monitor: soc1=%.0f%%  soc2=%.0f%%", soc1, soc2)

    if ser and ser.is_open:
        ser.close()


if __name__ == "__main__":
    try:
        main()
    except rospy.ROSInterruptException:
        pass