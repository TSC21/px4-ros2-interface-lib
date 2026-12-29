"""The same without shared memory. Its waits use the clock of the computer, which clockstep.c does not shift"""
# clockstep
# env: FASTDDS_BUILTIN_TRANSPORTS=UDPv4
import clock_steps
clock_steps.run(clock_steps.shift)
