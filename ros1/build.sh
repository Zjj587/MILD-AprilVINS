#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-only
set -eo pipefail

if [[ $# -ne 1 ]]; then
    echo "Usage: $0 /absolute/path/to/vins_ws" >&2
    exit 2
fi
here="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
workspace="$1"
if [[ "$workspace" != /* || "$workspace" =~ [[:space:]] ]]; then
    echo "Use an absolute workspace path without whitespace (catkin requirement)." >&2
    exit 2
fi
if [[ ! -f /opt/ros/noetic/setup.bash ]]; then
    echo "ROS 1 Noetic is required; see ros1/README.md." >&2
    exit 2
fi
source /opt/ros/noetic/setup.bash
set -u
mkdir -p "$workspace"
catkin_make -C "$workspace" --source "$here/src" \
    -DPYTHON_EXECUTABLE=/usr/bin/python3 \
    -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_C_COMPILER="${CC:-gcc}" -DCMAKE_CXX_COMPILER="${CXX:-g++}" \
    -DCMAKE_POLICY_VERSION_MINIMUM=3.5 \
    -DDETECT_CUDA=OFF -DENABLE_VWORKS=OFF -DENABLE_BACKWARD=OFF \
    -j"${JOBS:-2}"
