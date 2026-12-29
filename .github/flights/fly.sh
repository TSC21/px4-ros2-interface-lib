#!/usr/bin/env bash
# fly.sh NAME   Starts the DDS agent, PX4 in SIH and the flight NAME.py
cd "$(dirname "$0")" || exit 1; F=$PWD; n=$1; L=${LOGS:-/tmp/logs}; mkdir -p $L /tmp/px4
. /opt/ros/${ROS_DISTRO:-jazzy}/setup.bash; . /opt/ws/install/setup.bash; [ -z "${OVERLAY:-}" ] || . $OVERLAY/local_setup.bash
B=/opt/px4/build/px4_sitl_sih; export PATH=$B/bin:$PATH LOGDIR=$L PYTHONUNBUFFERED=1
export PX4_SIM_MODEL=$(sed -n 's/^# model: //p' $n.py); export PX4_SIM_MODEL=${PX4_SIM_MODEL:-sihsim_quadx} PX4_PARAM_SDLOG_MODE=-1
for p in $(sed -n 's/^# params: //p' $n.py); do export "PX4_PARAM_$p"; done
for e in $(sed -n 's/^# env: //p' $n.py); do export "$e"; echo "with $e"; done  # For all processes: the agent, the server and the application
# With "# clockstep" the time of the agent, the server and the application can be shifted, not the one of PX4 or of the computer
PRE=; if grep -q '^# clockstep' $n.py; then gcc -shared -fPIC -O1 -o /tmp/clockstep.so clockstep.c -ldl && head -c 8 /dev/zero > /tmp/clock_offset && PRE=/tmp/clockstep.so; fi
LD_PRELOAD=$PRE MicroXRCEAgent udp4 -p 8888 > $L/agent.log 2>&1 & echo $! > /tmp/agent.pid
(cd /tmp/px4 && exec px4 $B/etc -s etc/init.d-posix/rcS -d > $L/px4.log 2>&1) &
for i in $(seq 60); do grep -q 'Startup script returned successfully' $L/px4.log && break; sleep 1; done; sleep 5
# Set and read them once more, because the simulator changes defaults after it has read the environment. COM_MODE_ARM_CHK is 0 on a real vehicle
for p in COM_MODE_ARM_CHK=0 $(sed -n 's/^# params: //p' $n.py); do
  px4-param set ${p%%=*} ${p#*=} > /dev/null; v=$(px4-param show -q ${p%%=*} 2>&1 | tail -1); echo "PX4 says ${p%%=*} = $v"
  awk -v a="$v" -v b="${p#*=}" 'BEGIN { exit !(a ~ /^-?[0-9.]+$/ && a + 0 == b + 0) }' || { echo "flight $n: exit 3, it should be ${p#*=}"; exit 3; }
done
echo "$(readlink -f "$(which px4)"): $(px4-ver git 2>&1 | tr '\n' ' ')"
LD_PRELOAD=$PRE timeout 1500 python3 $F/$n.py 2>&1 | tee $L/flight.log; rc=${PIPESTATUS[0]}
echo "flight $n: exit $rc"; echo "---- server"; cat $L/server.log 2>/dev/null; [ $rc = 0 ] || { echo "---- px4"; grep -aE 'WARN|ERROR|INFO  \[(commander|navigator)' $L/px4.log | tail -60; }
exit $rc
