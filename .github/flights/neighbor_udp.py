# env: FASTDDS_BUILTIN_TRANSPORTS=UDPv4
"""Fast DDS without shared memory: a harmless ROS 2 program dies beside the server in flight, see neighbor.py. This measures, it does not judge"""
import neighbor

neighbor.run("Fast DDS without shared memory")
