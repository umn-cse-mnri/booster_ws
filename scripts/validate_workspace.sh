#!/usr/bin/env bash
set -euo pipefail

cd "$(git rev-parse --show-toplevel)"

export AMENT_TRACE_SETUP_FILES=""
export AMENT_PYTHON_EXECUTABLE="/usr/bin/python3"

ROS_SETUP="/opt/ros/jazzy/setup.bash"
if [[ ! -f "$ROS_SETUP" ]]; then
  echo "Missing $ROS_SETUP" >&2
  exit 1
fi

source "$ROS_SETUP"

colcon build --symlink-install --packages-select \
  k1_interfaces k1_description k1_control k1_locomotion k1_bringup

export COLCON_TRACE=""
export COLCON_PYTHON_EXECUTABLE="/usr/bin/python3"
source install/setup.bash

python3 -m pytest -q tests/test_control_mock_contract.py \
  tests/test_control_safety_model.py tests/test_real_launch_safety.py \
  tests/test_policy_deployment_gate.py tests/test_policy_rollout_gate.py \
  tests/test_joint_mapping_gate.py tests/test_custom_commission_gate.py \
  tests/test_real_launch_preflight.py

echo "Validation complete: ROS build and deployment Python tests passed."
