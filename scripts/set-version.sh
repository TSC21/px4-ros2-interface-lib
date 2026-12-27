#! /bin/bash
# Write the version of a release into the package.xml of both packages, and the
# versions of px4_msgs that fit. The library only runs with the messages it was
# built with, and without this range apt could install the ones of another PX4.
#
# Usage: scripts/set-version.sh VERSION PX4_MSGS_VERSION
# Run it in the folder with the packages.
set -euo pipefail

version="$1"
px4_msgs="$2"
minor="${version%.*}"
next="${minor%.*}.$((${minor#*.} + 1)).0"

sed -i -E \
  -e "s|<version>.*</version>|<version>$version</version>|" \
  -e "s|<depend.*>px4_msgs</depend>|<depend version_gte=\"$px4_msgs\" version_lt=\"$next\">px4_msgs</depend>|" \
  -e "s|<depend.*>px4_ros2_cpp</depend>|<depend version_gte=\"$version\" version_lt=\"$next\">px4_ros2_cpp</depend>|" \
  px4_ros2_cpp/package.xml px4_ros2_py/package.xml
