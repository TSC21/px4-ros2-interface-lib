#!/bin/bash
# shellcheck disable=SC2016,SC2086 # the commands in single quotes run in the container, LIMITS is a list
# Install the packages of a release in a clean container, build the goto examples with them and fly one with PX4 in simulation.
# Usage: try_release.sh ROS_DISTRO PX4_VERSION FOLDER_WITH_PACKAGES FOLDER_WITH_EXAMPLES OUTPUT_FOLDER
n=${PREFIX:-try}; distro=$1; px4_version=$2; debs=$(readlink -f "$3"); examples=$(readlink -f "$4"); mkdir -p "$5"; out=$(readlink -f "$5")
clean() { docker logs "$n-px4" > "$out/px4.log" 2>&1; docker logs "$n-agent" > "$out/agent.log" 2>&1; docker rm -f "$n-user" "$n-agent" "$n-px4" > /dev/null 2>&1; }
trap clean EXIT; set -e
px4() { docker exec "$n-px4" sh -c "/opt/px4/bin/px4-$*" 2>&1; }
user() { docker exec "$n-user" bash -c "$*"; }
state() { px4 listener "$1" 1 | awk -v k="$2:" '$1 == k {print $2; exit}'; }

docker run -d --name "$n-px4" --ipc shareable $LIMITS "px4io/px4-sitl:$px4_version" -d > /dev/null
docker run -d --name "$n-agent" --network "container:$n-px4" --ipc "container:$n-px4" $LIMITS px4io/px4-sitl-ros2:latest MicroXRCEAgent udp4 -p 8888 > /dev/null
docker run -d --name "$n-user" --network "container:$n-px4" --ipc "container:$n-px4" $LIMITS -v "$debs":/root/Downloads:ro -v "$examples":/examples:ro -w /root "ros:$distro-ros-base" sleep infinity > /dev/null

user '. /etc/os-release; echo "$PRETTY_NAME, $(dpkg --print-architecture), ROS $ROS_DISTRO, $(dpkg -l | grep -c "^ii.*px4") PX4 packages before"; ls Downloads'
user 'apt-get update -qq && cd Downloads && apt install -y ./ros-*.deb' > "$out/install.log" 2>&1
user 'dpkg-query -W -f "installed: \${Package} \${Version} \${Architecture}\n" "ros-*-px4-*"'
user '. /opt/ros/$ROS_DISTRO/setup.bash; mkdir -p ws/src && cp -r /examples ws/src/ && cd ws && MAKEFLAGS=-j2 colcon build --packages-select example_mode_goto_cpp example_mode_goto_py' > "$out/build.log" 2>&1
echo "built: example_mode_goto_cpp and example_mode_goto_py"

docker exec -d "$n-user" bash -c '. ws/install/setup.bash; ros2 run example_mode_goto_cpp example_mode_goto > /root/cpp.log 2>&1'
for i in $(seq 90); do user 'cat cpp.log' | grep -q 'Got RegisterExtComponentReply' && break; sleep 1; done
user 'cat cpp.log' | grep -E 'Registering|Got Register|ncompatible' | sed 's/^/  /'
px4 ver all | grep -E 'PX4 (git-hash|version)' | sed 's/^/  /'
for i in $(seq 90); do px4 commander check | grep -q -i 'preflight check: ok' && break; sleep 1; done
px4 commander takeoff | tail -n 1; sleep 15; px4 commander mode ext1 | tail -n 1
for i in $(seq 180); do
  echo "$i nav_state $(state vehicle_status nav_state) x $(state vehicle_local_position x) y $(state vehicle_local_position y) z $(state vehicle_local_position z)" >> "$out/path.txt"
  [ "$(state mode_completed nav_state)" = 23 ] && break; sleep 1
done
user 'cat cpp.log' > "$out/cpp.log"; grep -i -E 'activat|error|warn' "$out/cpp.log" | sed 's/^/  /' || true
awk '$3 == 23 {n++; if ($5 > x) x = $5; if ($7 > y) y = $7} END {printf "  %d samples in the mode, farthest north %.1f m, farthest east %.1f m\n", n, x, y}' "$out/path.txt"
px4 listener mode_completed 1 | grep -E 'nav_state|result' | sed 's/^/  mode_completed/'
if [ "$(state mode_completed nav_state)" != 23 ] || [ "$(state mode_completed result)" != 0 ]; then echo "FAILED: the C++ example did not complete"; tail -n 3 "$out/path.txt"; exit 1; fi
echo "RESULT the C++ example flew its triangle and completed"

docker exec -d "$n-user" bash -c '. ws/install/setup.bash; python3 -m example_mode_goto_py.mode > /root/py.log 2>&1'
for i in $(seq 60); do user 'cat py.log' | grep -q 'Got RegisterExtComponentReply' && break; sleep 1; done
user 'cat py.log' > "$out/py.log"; if grep -q 'Got RegisterExtComponentReply' "$out/py.log"; then echo "RESULT the Python example registered with PX4"; else echo "FAILED: the Python example did not register"; tail -n 5 "$out/py.log"; exit 1; fi
