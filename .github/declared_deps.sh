#!/bin/bash
# Build px4_ros2_cpp and px4_ros2_py like the ROS build farm: a bare Ubuntu with only the build dependencies that debian/control names.
# Usage: declared_deps.sh ROS_DISTRO VERSION FOLDER_WITH_PX4_MSGS_PACKAGE SOURCE_FOLDER OUTPUT_FOLDER
set -e
if [ "$1" = inside ]; then
  distro=$2; version=$3; export DEBIAN_FRONTEND=noninteractive
  # shellcheck disable=SC1091 # only there in the container
  . /etc/os-release
  apt-get update -qq; apt-get install -y -qq --no-install-recommends curl ca-certificates > /dev/null 2>&1
  # Rolling for Ubuntu 26.04 is only in the testing repository, the official image uses it too
  source=ros2-apt-source; [ "$distro" = rolling ] && source=ros2-testing-apt-source
  curl -sSL -o /tmp/s.deb "https://github.com/ros-infrastructure/ros-apt-source/releases/download/1.2.0/${source}_1.2.0.${VERSION_CODENAME}_all.deb"
  apt-get install -y -qq /tmp/s.deb > /dev/null 2>&1; apt-get update -qq
  apt-get install -y -qq --no-install-recommends build-essential debhelper fakeroot dpkg-dev > /dev/null 2>&1
  echo "$PRETTY_NAME, ROS packages before: $(dpkg -l | grep -c '^ii  ros-' || true)"
  apt-get install -y -qq --no-install-recommends /debs/ros-"$distro"-px4-msgs_*.deb > /tmp/msgs.log 2>&1 || { tail -n 15 /tmp/msgs.log; echo "FAILED: px4_msgs does not install"; exit 1; }
  cp -r /src/px4_ros2_cpp /src/px4_ros2_py /tmp
  for p in cpp py; do
    cd "/tmp/px4_ros2_$p"
    DEB_BUILD_PROFILES=nocheck apt-get build-dep -y -qq --no-install-recommends ./ > "/out/$p.builddep.log" 2>&1
    echo "px4_ros2_$p: build dependencies installed, ROS_DISTRO from setup.sh is '$(env -i sh -c ". /opt/ros/$distro/setup.sh; echo \$ROS_DISTRO" 2> /dev/null)'"
    env -u ROS_DISTRO DEB_BUILD_PROFILES=nocheck DEB_BUILD_OPTIONS="nocheck parallel=$(nproc)" fakeroot debian/rules binary > "/out/$p.log" 2>&1 || { grep -n -E 'error|Error|No module' "/out/$p.log" | head -n 8; echo "FAILED: px4_ros2_$p"; exit 1; }
    apt-get install -y -qq --no-install-recommends "/tmp/ros-$distro-px4-ros2-${p}_$version"*.deb > /dev/null 2>&1; echo "px4_ros2_$p: built and installed"
  done
  echo "RESULT both packages build with their declared dependencies"; exit
fi
distro=$1; version=$2; debs=$(readlink -f "$3"); src=$(readlink -f "$4"); mkdir -p "$5"; out=$(readlink -f "$5"); self=$(readlink -f "$0")
docker run --rm -v "$src":/src -w /src -e "VERSION=$version" "ros:$distro-ros-base" bash -ec '
  apt-get update -qq; apt-get install -y -qq --no-install-recommends python3-bloom > /dev/null 2>&1
  for p in px4_msgs px4_ros2_cpp; do echo "$p: {ubuntu: [ros-$ROS_DISTRO-${p//_/-}]}"; done > /tmp/rosdep.yaml
  echo "yaml file:///tmp/rosdep.yaml" > /etc/ros/rosdep/sources.list.d/10-px4.list; rosdep update > /dev/null 2>&1 || (sleep 30; rosdep update) || (sleep 60; rosdep update)
  for p in px4_ros2_cpp px4_ros2_py; do cd /src/$p; sed -i "s|<version>.*</version>|<version>$VERSION</version>|" package.xml; bloom-generate rosdebian > /dev/null; done
  . /etc/os-release; echo $VERSION_CODENAME > /src/codename'
docker run --rm -v "$src":/src:ro -v "$debs":/debs:ro -v "$out":/out -v "$self":/run.sh:ro "ubuntu:$(cat "$src/codename")" bash /run.sh inside "$distro" "$version"
