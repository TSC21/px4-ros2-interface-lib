#! /bin/bash
# Build Debian packages of px4_msgs and the library for one ROS distribution.
# Needs root, so run it in a ROS container. The packages end up in packages/:
#
#   docker run --rm -v "$PWD":/src -w /src ros:jazzy-ros-base scripts/build-debian-packages.sh
#
# Environment:
#   VERSION   version of the packages (default: the one in package.xml)
#   PX4_MSGS  release of px4_msgs to build with, together with VERSION
set -eo pipefail

scripts="$(dirname "$(readlink -f "$0")")"
out_dir="$PWD/packages"
build_dir="$(mktemp -d)"
mkdir -p "$out_dir"

apt-get update
apt-get install -y --no-install-recommends python3-bloom debhelper dh-python fakeroot

vcs import "$build_dir" < dependencies.repos
cp -r px4_ros2_cpp px4_ros2_py "$build_dir"
if [ -n "$VERSION" ]; then
  git -C "$build_dir/px4_msgs" checkout "v$PX4_MSGS"
  (cd "$build_dir" && "$scripts/set-version.sh" "$VERSION" "$PX4_MSGS")
fi

# rosdep does not know the packages that are only built here
for package in px4_msgs px4_ros2_cpp; do
  echo "$package: {ubuntu: [ros-$ROS_DISTRO-${package//_/-}]}"
done > /tmp/rosdep.yaml
echo "yaml file:///tmp/rosdep.yaml" > /etc/ros/rosdep/sources.list.d/10-px4.list
# The download of the lists fails now and then
rosdep update || (sleep 30; rosdep update) || (sleep 60; rosdep update)

for package in px4_msgs px4_ros2_cpp px4_ros2_py; do
  cd "$build_dir/$package"
  rosdep install --from-paths . -y
  bloom-generate rosdebian
  DEB_BUILD_OPTIONS=nocheck fakeroot debian/rules binary
  apt-get install -y "$build_dir"/ros-*.deb # the next package needs it
  mv "$build_dir"/ros-*.deb "$out_dir"
done
