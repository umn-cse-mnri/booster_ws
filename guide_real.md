# Booster K1 Real-Robot Deployment Status

> **This workspace is not currently a validated real-robot deployment. Do not
> use it to command a physical K1.** In particular, do not set
> `enable_hardware:=true` in `real.launch.py` or use old motion/stop examples
> from archived notes.

## Current status

`ros2 launch k1_bringup real.launch.py` is not a supported operating
procedure. The launch file leaves its hardware bridge disabled by default.
The bridge executable wiring does not match the target provided by `k1_control`,
and the SDK bridge, required state inputs, mode transitions, and safety
behavior have not been verified together. A successful ROS launch would not
prove that a robot can be controlled safely.

The workspace's Docker setup is for Isaac Sim training. It is not a prepared
container environment for real-robot operation.

## Recommended starting point

For physical-robot operation, follow Booster's current
[`booster_deploy`](https://github.com/BoosterRobotics/booster_deploy)
documentation and verify its firmware and runtime requirements with Booster
for the specific robot. Do not assume the host ROS distribution, IP address,
or SDK version in old workspace notes applies to your unit.

The [ROS deployment investigation](docs/k1_ros_deployment_plan.md) records
repository findings and open questions. It is research, **not an approved
hardware runbook**.

The [real-robot launch validation plan](docs/real_robot_launch_validation.md)
defines the staged offline, state-only, suspended, and policy commissioning
sequence that should precede physical use.

## Work required before this workspace can be used

1. Select and document a vendor-supported command/state interface and target
   deployment location.
2. Resolve and test the bridge executable/package wiring without hardware
   commands.
3. Verify policy inputs, joint mapping, control mode handling, and safe failure
   behavior against the selected interface.
4. Add automated tests using a mock or non-actuating adapter.
5. Perform any physical commissioning only under Booster's documented
   procedure and appropriate supervision.

Until those checks are complete, use simulation-only workflows in this
workspace.

## Implemented safeguards

The SDK bridge now includes guarded mode requests, low-state and IMU publication,
serial LowState/LowCmd defaults, watchdog-driven damping, measured-pose ramping,
joint-limit clamping, and effort-limited gain control. Custom mode remains disabled
unless explicitly requested. These changes are not yet verified on physical hardware;
a successful ROS launch would not prove that a robot can be controlled safely.

## Implementation and verification status

The following repository work is implemented and covered by offline/build tests:

- Policy manifest and export validation gates.
- Policy action, joint-limit, target-rate, and MuJoCo action-authority checks.
- State-only IMU and joint-state publication plus SDK status and fall-state reporting.
- Separate Prepare, Custom, motion, policy-monitor, commissioning-limit, and staged launch-profile controls.
- Offline 22-joint mapping and ankle-crank calibration scaffolding.
- A staged preflight that rejects conflicting launch profile combinations.

The following work is still required before the workspace is hardware-ready:

- Real deployable policy exports instead of unresolved Git LFS pointers.
- Real policy-in-the-loop rollout with deployment gains.
- Physical network/DDS, firmware, joint/sign, ankle-crank, IMU, E-stop, and fall-state calibration.
- Hardware-confirmed Prepare ramping, zero-velocity hold, supervisor stop, and damping behavior.
- Vendor or robot-owner approval of the commissioning procedure and firmware/runtime requirements.

Passing the workspace validator or launch preflight is not evidence that physical control is safe.
