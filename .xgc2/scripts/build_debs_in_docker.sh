#!/usr/bin/env bash
set -euo pipefail
if [[ -n "${XGC2_APT_OVERLAY_URL:-}" ]]; then
  echo "Only the published package index is supported." >&2
  exit 1
fi
repo_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
image=ghcr.io/xgc-team/xgc2-images/xgc2-build-focal-full-noetic:1.0.8@sha256:fce2d76fddf4f6439bf0a188249b731650febdc163befc360bed186b269d252a
cxx="g++"
work_dir=""
output_dir=""
zenoh_prefix="${XGC2_ZENOHC_PREFIX:-}"
while [[ $# -gt 0 ]]; do
  case "$1" in
    --image) image="$2"; shift 2 ;;
    --cxx) cxx="$2"; shift 2 ;;
    --work-dir) work_dir="$2"; shift 2 ;;
    --output-dir) output_dir="$2"; shift 2 ;;
    --zenoh-prefix) zenoh_prefix="$2"; shift 2 ;;
    *) echo "unknown argument: $1" >&2; exit 1 ;;
  esac
done
test -n "$work_dir" && test -n "$output_dir"
# An explicit offline SDK is a declared dependency input. Otherwise use the
# published Focal SDK; never compile a second Zenoh implementation here.
external_sdk=0
sdk_mount=()
if [[ -n "$zenoh_prefix" ]]; then
  if [[ ! -f "$zenoh_prefix/include/zenoh.h" || ! -f "$zenoh_prefix/lib/libzenohc.a" ]]; then
    echo "the supplied Zenoh SDK prefix is incomplete" >&2; exit 1
  fi
  zenoh_prefix="$(cd "$zenoh_prefix" && pwd)"
  sdk_mount=(-v "$zenoh_prefix:/zenoh-sdk:ro")
  external_sdk=1
fi
if [[ -z "$cxx" ]]; then
  echo "--cxx must select a preprovisioned C++17 compiler in the controlled Noetic image" >&2
  exit 1
fi
install -d "$work_dir" "$output_dir"
work_dir="$(cd "$work_dir" && pwd)"
output_dir="$(cd "$output_dir" && pwd)"
host_uid="$(id -u)"
host_gid="$(id -g)"
# Build as the calling user. Runtime models are loaded only for tests.
docker run --rm -i --cpus 1 \
  -e XGC2_APT_SOURCE_URL -e XGC2_DEPENDENCY_SET_DIGEST \
  -e HOME=/tmp -e ROS_HOME=/tmp/ros-home -e ROS_LOG_DIR=/tmp/ros-log -e ROS_IP=127.0.0.1 \
  -e XGC2_BUILD_CXX="$cxx" -e XGC2_EXTERNAL_ZENOHC="$external_sdk" \
  -e XGC2_RUN_SOURCE_TESTS="${XGC2_RUN_SOURCE_TESTS:-1}" \
  -e HOST_UID="$host_uid" -e HOST_GID="$host_gid" \
  -v "$repo_root:/source:ro" "${sdk_mount[@]}" -v "$work_dir:/work" -v "$output_dir:/out" \
  "$image" bash -s <<'EOF'
set -eo pipefail
# The Noetic build image owns protoc and its development headers.
if ! command -v protoc >/dev/null || [[ ! -r /usr/include/google/protobuf/message.h ]]; then
  echo "Build image requires protobuf-compiler and libprotobuf-dev" >&2
  exit 1
fi
bash /source/.xgc2/scripts/product-apt.sh focal
apt-get -o APT::Update::Error-Mode=any update
if [[ "$XGC2_EXTERNAL_ZENOHC" != 1 ]]; then
  zenoh_version="$(bash /source/.xgc2/scripts/sdk-version.sh xgc-zenoh focal)"
  apt-get install -y --no-install-recommends "xgc-zenoh=$zenoh_version"
fi
xrpc_version="$(bash /source/.xgc2/scripts/sdk-version.sh libxgc-xrpc-dev focal)"
protobuf_version="$(bash /source/.xgc2/scripts/sdk-version.sh xgc-protobuf-dev focal)"
vrpn_version="$(bash /source/.xgc2/scripts/sdk-version.sh xgc-vrpn-zenoh-dev focal)"
apt-get install -y --no-install-recommends "libxgc-xrpc-dev=$xrpc_version" "xgc-protobuf-dev=$protobuf_version" "xgc-vrpn-zenoh-dev=$vrpn_version"
chown "${HOST_UID}:${HOST_GID}" /work /out
python3 -c 'import os,sys; os.setgid(int(os.environ["HOST_GID"])); os.setuid(int(os.environ["HOST_UID"])); os.execvp("bash", ["bash", "-c", sys.argv[1]])' '
set -eo pipefail
unset ROS_HOSTNAME
source /opt/ros/noetic/setup.bash
set -u
command -v "$XGC2_BUILD_CXX" >/dev/null
if [[ "$XGC2_EXTERNAL_ZENOHC" == 1 ]]; then
  sdk_prefix=/zenoh-sdk
else
  sdk_prefix=/opt/xgc/zenoh
fi
ros_prefix_path="${CMAKE_PREFIX_PATH:-/opt/ros/noetic}"
ros_prefix_path="${ros_prefix_path//:/;}"
cmake -S /source -B /work/build -DCMAKE_CXX_COMPILER="$XGC2_BUILD_CXX" -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH="$sdk_prefix;$ros_prefix_path" -DCMAKE_INSTALL_PREFIX=/opt/ros/noetic -DCATKIN_ENABLE_TESTING=ON
cmake --build /work/build -j1
'
if [[ "$XGC2_RUN_SOURCE_TESTS" == 1 ]]; then
fs150="$(bash /source/.xgc2/scripts/sdk-version.sh ros-noetic-xgc-fs150-description focal)"
scout="$(bash /source/.xgc2/scripts/sdk-version.sh ros-noetic-xgc-scout-description focal)"
mecanum="$(bash /source/.xgc2/scripts/sdk-version.sh ros-noetic-xgc-mecanum-description focal)"
apt-get install -y --no-install-recommends "ros-noetic-xgc-fs150-description=$fs150" "ros-noetic-xgc-scout-description=$scout" "ros-noetic-xgc-mecanum-description=$mecanum"
fi
python3 -c 'import os,sys; os.setgid(int(os.environ["HOST_GID"])); os.setuid(int(os.environ["HOST_UID"])); os.execvp("bash", ["bash", "-c", sys.argv[1]])' '
set -eo pipefail
unset ROS_HOSTNAME
source /opt/ros/noetic/setup.bash
set -u
command -v "$XGC2_BUILD_CXX" >/dev/null
if [[ "$XGC2_EXTERNAL_ZENOHC" == 1 ]]; then
  sdk_prefix=/zenoh-sdk
else
  sdk_prefix=/opt/xgc/zenoh
fi
if [[ "$XGC2_RUN_SOURCE_TESTS" == 1 ]]; then
  cmake --build /work/build --target tests -j1
  cmake --build /work/build --target run_tests -j1
  catkin_test_results /work/build/test_results
  python3 /source/test/tf_origin_probe.py /work/build/devel/lib/xgc2_ros_visualizer/xgc2_ros_visualizer_node
  python3 /source/test/relay_demand_probe.py /work/build/devel/lib/xgc2_ros_visualizer/xgc2_ros_visualizer_node
  python3 /source/test/zenoh_profile_probe.py \
    /work/build/devel/lib/xgc2_ros_visualizer/xgc2_ros_visualizer_node \
    /work/build/devel/lib/xgc2_ros_visualizer/zenoh_test_peer
fi
DESTDIR=/work/install cmake --install /work/build
ZENOHC_PREFIX="$sdk_prefix" /source/.xgc2/scripts/package_debs.sh --install-root /work/install --output-dir /out
'
EOF
docker run --rm -i --cpus 1 \
  -e XGC2_APT_SOURCE_URL -e XGC2_DEPENDENCY_SET_DIGEST \
  -e HOME=/tmp -e ROS_HOME=/tmp/ros-home -e ROS_LOG_DIR=/tmp/ros-log -e ROS_IP=127.0.0.1 \
  -e XGC2_RUN_LONG_TESTS="${XGC2_RUN_LONG_TESTS:-0}" \
  -v "$repo_root:/source:ro" -v "$output_dir:/out:ro" \
  "$image" bash -s <<'EOF'
set -eo pipefail
unset ROS_HOSTNAME
bash /source/.xgc2/scripts/product-apt.sh focal
apt-get -o APT::Update::Error-Mode=any update
fs150="$(bash /source/.xgc2/scripts/sdk-version.sh ros-noetic-xgc-fs150-description focal)"
scout="$(bash /source/.xgc2/scripts/sdk-version.sh ros-noetic-xgc-scout-description focal)"
mecanum="$(bash /source/.xgc2/scripts/sdk-version.sh ros-noetic-xgc-mecanum-description focal)"
apt-get install -y --no-install-recommends "ros-noetic-xgc-fs150-description=$fs150" "ros-noetic-xgc-scout-description=$scout" "ros-noetic-xgc-mecanum-description=$mecanum"
debs=(/out/ros-noetic-xgc-ros-visualizer_*.deb)
test "${#debs[@]}" -eq 1
apt-get install -y --no-install-recommends "${debs[0]}"
source /opt/ros/noetic/setup.bash
set -u
/source/.xgc2/scripts/check_installed_packages.sh
EOF
