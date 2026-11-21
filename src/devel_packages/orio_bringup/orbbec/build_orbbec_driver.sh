#!/usr/bin/env bash
# Build the Orbbec Astra Pro Plus ROS driver (OrbbecSDK_ROS1, `main` branch: the one that still
# supports OpenNI-era Orbbec cameras such as this one, USB 2bc5:060f) into its own catkin
# workspace under src/git_packages/orbbec_ws. That folder is mounted into orio_docker_container,
# so the build survives container restarts and the orio image is not changed.
#
#   bash src/devel_packages/orio_bringup/orbbec/build_orbbec_driver.sh          # build (or rebuild)
#   bash src/devel_packages/orio_bringup/orbbec/build_orbbec_driver.sh --clean  # wipe build/devel first
#
# How: a throwaway container from the orio image, with the same mounts, so every path matches
# the real container. Build-only packages (libdw-dev, libudev-dev) are installed in that
# throwaway container only. The driver links libdw (for crash stack traces), whose runtime
# library the orio image lacks, so libdw.so.1 is copied into orbbec_ws/runtime_libs and the
# binaries find it through their rpath. Needs network access for apt and the git clone.
set -euo pipefail

REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../../.." && pwd)"
IMAGE="${ORIO_IMAGE:-orio_docker:latest}"
WS_HOST="$REPO/src/git_packages/orbbec_ws"
WS="/home/ros_ws/src/git_packages/orbbec_ws"          # the same folder inside the container
URL=https://github.com/orbbec/OrbbecSDK_ROS1.git
BRANCH=main
COMMIT="${ORBBEC_DRIVER_COMMIT:-fb43982}"            # tested 2026-11-20 with the Astra Pro Plus

[ "${1:-}" = "--clean" ] && rm -rf "${WS_HOST:?}/build" "${WS_HOST:?}/devel"
mkdir -p "$WS_HOST/src"
touch "$WS_HOST/CATKIN_IGNORE"     # keep the main workspace's catkin_make out of this folder
if [ ! -d "$WS_HOST/src/OrbbecSDK_ROS1/.git" ]; then
    git clone -b "$BRANCH" "$URL" "$WS_HOST/src/OrbbecSDK_ROS1"
fi
git -C "$WS_HOST/src/OrbbecSDK_ROS1" fetch -q origin "$BRANCH" || true
git -C "$WS_HOST/src/OrbbecSDK_ROS1" checkout -q "$COMMIT"
echo "driver source: $(git -C "$WS_HOST/src/OrbbecSDK_ROS1" log -1 --format='%h %cd' --date=short)"

docker run --rm --network host \
    -v "$REPO/src/git_packages:/home/ros_ws/src/git_packages" \
    -v "$REPO/src/devel_packages:/home/ros_ws/src/devel_packages" \
    --entrypoint bash "$IMAGE" -c "
set -e
export DEBIAN_FRONTEND=noninteractive
apt-get update -qq
apt-get install -y -qq libdw-dev libudev-dev >/dev/null
mkdir -p $WS/runtime_libs && cd /tmp && apt-get download -qq libdw1
dpkg -x libdw1_*.deb /tmp/libdw && cp -a /tmp/libdw/usr/lib/x86_64-linux-gnu/libdw* $WS/runtime_libs/
source /home/ros_ws/devel/setup.bash
cd $WS && catkin_make -DCMAKE_BUILD_TYPE=Release -DCMAKE_BUILD_RPATH=$WS/runtime_libs 2>&1 | tail -n 25
chown -R $(id -u):$(id -g) $WS
"
echo "built: $WS_HOST/devel (source $WS/devel/setup.bash inside the container)"
