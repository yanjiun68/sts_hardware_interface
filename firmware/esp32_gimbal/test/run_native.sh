#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
build=$(mktemp -d)
trap 'rm -rf "$build"' EXIT
description=../../../urdf_moveit/gimbal_v4_description
sdk=../../include/SCServo_STS
python3 "$description/scripts/joint_limits.py" \
  "$description/urdf/gimbal_nominal_servo.urdf" "$build/gimbal_limits.hpp" --cpp
flags=(-std=c++11 -Wall -Wextra -Werror -pedantic -I include -I "$build")
"${CXX:-g++}" "${flags[@]}" src/gimbal.cpp test/controller_test.cpp -o "$build/controller_test"
"$build/controller_test"
echo 'controller_test passed'
"${CXX:-g++}" "${flags[@]}" -I test/fakes -I "$sdk/include/scservo" \
  '-DGIMBAL_REVISION="native-test"' src/gimbal.cpp src/devices.cpp \
  "$sdk/src/SCS.cpp" test/firmware_test.cpp -o "$build/firmware_test"
"$build/firmware_test"
echo 'firmware_test passed'
