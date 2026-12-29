# env: RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
# apt: ros-jazzy-rmw-cyclonedds-cpp
"""Cyclone DDS: a harmless ROS 2 program dies beside the server in flight, see neighbor.py. This measures, it does not judge"""
import neighbor

neighbor.run("Cyclone DDS")
