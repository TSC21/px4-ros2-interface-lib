"""A square of 10 m, written with nothing but the user page"""

import math
import time

import rclpy
from px4_ros2_sdk import Vehicle

from px4_ros2_sdk_interfaces.msg import Reason

SIDE = 10
HEIGHT = 5

CORNERS = [
    (SIDE, 0, math.radians(0)),
    (SIDE, SIDE, math.radians(90)),
    (0, SIDE, math.radians(180)),
    (0, 0, math.radians(270)),
]


def finish(task, what):
    """Show the distance until the call has ended, then say how it ended."""
    while not task.done():
        print(f"{what}: {task.distance_remaining():.1f} m left")
        time.sleep(1)
    result = task.wait()
    print(f"{what}: {result.reason} {result.message}")
    return result


def fly_square(vehicle):
    result = finish(vehicle.takeoff(HEIGHT), "takeoff")
    while result.reason == Reason.NOT_ACTIVE:
        print("Please select ROS 2 SDK in QGroundControl")
        time.sleep(2)
        result = finish(vehicle.takeoff(HEIGHT), "takeoff")
    if not result.success:
        return

    for north, east, heading in CORNERS:
        result = finish(
            vehicle.go_to(north=north, east=east, up=HEIGHT, heading=heading),
            f"corner {north}, {east}",
        )
        if result.reason == Reason.PILOT:
            return
        if not result.success:
            break

    finish(vehicle.land(), "land")


rclpy.init()
vehicle = Vehicle(rclpy.create_node("square"))
try:
    fly_square(vehicle)
except KeyboardInterrupt:
    print("Ctrl-C, landing")
    finish(vehicle.land(), "land")
finally:
    rclpy.shutdown()
