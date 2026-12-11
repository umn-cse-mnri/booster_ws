# Real-Robot Launch Validation Plan

> **Status: planning and implementation in progress.**
> This is not a hardware operating procedure. Do not enable `enable_hardware`, publish policy commands, or enter Custom mode on a physical K1 until the applicable gate below has been passed under the supervised Booster procedure.

## Goal

Move gradually from offline policy validation to a reviewed, supervised hardware launch:

```bash
ros2 launch k1_bringup real.launch.py
```

The final launch must expose state, status, policy, mode, and stop behavior clearly enough that an operator can predict and reject unsafe actions before they reach the robot.

## Safety principles

1. Hardware remains opt-in and disabled by default.
2. State-only bringup publishes no `LowCmd`.
3. Custom mode is separate from hardware enablement and disabled by default.
4. Every motion stage has a current-pose hold and an explicit damping fallback.
5. A stale low-state sample, stale policy command, missing posture sample, or unconfirmed mode blocks motion.
6. Joint limits, rate limits, torque/effort limits, and a deployment-specific gain table are enforced.
7. Physical E-stop availability and spotter procedure are confirmed before the first commissioned command.

## Implementation status — December 11, 2026

Offline/build coverage is implemented, but physical hardware approval remains pending.

### Completed code branches

- `fix/real-deployment-policy-manifest`
- `fix/real-deployment-policy-rollout`
- `fix/real-deployment-state-only`
- `fix/real-deployment-mode-transition`
- `fix/real-deployment-bench-mapping`
- `fix/real-deployment-policy-monitor`
- `fix/real-deployment-custom-commission`
- `fix/real-deployment-launch-preflight`

## Validation ladder

### Stage 0 — Offline policy artifact validation

Work:

- Export the exact latest-policy TorchScript or ONNX artifact.
- Record policy input dimensions and layout beside the checkpoint.
- Record policy output dimensions, joint order, action scale, default pose, gains, control frequency, and history mode.
- Remove `base_lin_vel` if it is not measurable, or retrain and deploy a consistently zeroed/estimated equivalent.
- Verify stacked versus latest observation construction in tests.
- Replace the placeholder policy export; it must not be text or an older 48-dim artifact.

Required artifacts:

- `deployment.yaml` beside the policy
- Joint-order/hash assertion
- 50 Hz policy input/output contract
- Action-scale and default-pose documentation

**Gate:** pass policy shape, joint-order, observation-layout, action-scale, and export-load tests.

### Stage 1 — Policy-in-the-loop simulation

Work:

- Roll out the exported policy in MuJoCo or Gazebo using deployment gains.
- Gate commanded targets, not only reference-motion files.
- Check joint limits, velocity, acceleration, torque, foot penetration, self-collision, dynamic stability, and posture.
- Exercise stale low-state, stale command, NaN, unbounded output, process-crash, and mode-loss scenarios.
- Test that every failure leaves the robot holding or damping rather than continuing the policy.

**Gate:** repeated rollouts pass all limits and watchdog simulations with no fall, runaway command, or NaN.

### Stage 2 — State-only hardware bringup

Launch profile:

```text
enable_hardware=true
enable_motion=false
enable_custom=false
enable_policy=false
```

Work:

- Confirm the firmware and SDK/runtime versions with the robot owner or vendor.
- Verify DDS/network transport and sustained low-state receive rate.
- Publish `/k1_0/joint_states` and `/k1_0/imu`.
- Verify all 22 motor-state entries, URDF/SDK order, signs, and freshness.
- Compare reported upright IMU RPY/quaternion/gravity against a known upright pose.
- Verify fall-state availability and a separate diagnostic status topic.
- Confirm that no `LowCmd` is published and no mode is requested.

**Gate:** state remains fresh and internally consistent for an extended interval with no joint-state, sign, timestamp, or IMU anomalies.

### Stage 3 — Mode-transition commissioning in suspension or a fixture

Work:

- Confirm physical E-stop and spotter operation before the robot is powered for motion commissioning.
- Start from Damping.
- Request Prepare or another vendor-approved preparation mode.
- Poll and confirm the reported mode; do not assume a request succeeded.
- Ramp from measured pose to a preparation pose over approximately one second.
- Verify stop, watchdog, process-exit, and explicit shutdown-to-Damping behavior.
- Never first enter Custom mode on the ground with an untested policy.

**Gate:** repeated suspended or supported mode-transition and abort tests pass without unexpected motion.

### Stage 4 — Bench motor and ankle mapping test

Work:

- Exercise one joint at a time at low gain and small displacement.
- Verify command sign, feedback sign, and URDF index mapping.
- Verify head/arm limits and gains before leg motion.
- Exercise left/right ankle pitch and roll separately and compare crank feedback when available.
- Confirm torque estimates and effort clamps against real joint behavior.

**Gate:** all 22 joints pass position/sign/limit checks; ankle mapping is documented and vendor-confirmed if cranks are involved.

### Stage 5 — Suspended policy command hold

Launch profile:

```text
enable_hardware=true
enable_motion=true
enable_custom=false
enable_policy=true
```

The robot is mechanically supported. Start with policy output only if the selected interface permits it safely; otherwise monitor policy targets while publishing no motion.

Work:

- Start the policy with zero velocity command.
- Verify commanded targets remain reachable and isolated from unsafe arm/head motions.
- Verify fresh joint state, command, and posture conditions every cycle.
- Confirm output clamping, rate limiting, and watchdog hold behavior.
- Add an immediate stop service or action for supervisor-triggered motion shutdown.

**Gate:** suspended hold, stale-input abort, and supervisor stop are reliable.

### Stage 6 — Custom-mode policy commissioning

Only after Stages 0–5 pass:

- Enter Custom mode explicitly with `enable_custom=true`.
- Begin in a fixture or with the vendor-approved walking-prep configuration.
- Hold first, then apply zero and very small velocity commands.
- Approve forward, lateral, and yaw motion one command at a time.
- Use short durations, immediate stop access, and a spotter throughout.

**Gate:** posture, motion, and abort behavior are stable under the specific robot firmware and supervised procedure.

## Graduated real-robot ladder

1. State-only observation.
2. Standing hold.
3. Single-joint or small supported motions.
4. Minimum knee/ankle motion.
5. Zero-velocity policy hold.
6. Very small forward/lateral/yaw commands.
7. Short-duration walking in a controlled area.
8. Turning and disturbance recovery.
9. Full review profile.

Do not advance a stage based only on a successful ROS launch.

## Required implementation before first physical Custom mode

- `enable_motion` is independent of `enable_hardware` at the top-level real launch.
- State-only mode does not publish or initialize low-level motion commands.
- Mode confirmation is reported explicitly and repeated before Custom mode.
- Current-pose hold and 1-second ramp use measured pose, not zeroes.
- All policy targets include per-checkpoint gains and effort limits.
- Low-state and policy-command ages are visible as ROS parameters/status.
- Fall state and posture threshold can trigger damping.
- Supervisor stop and process-death behavior trigger the same damping path.
- No hardcoded placeholder policy may be started in real mode.
- Physical commissioning instructions come from the current Booster documentation and the robot owner; repository code does not replace them.

## Launch review matrix

| Profile | Hardware | Motion | Custom | Policy | Intended use |
|---|---:|---:|---:|---:|---|
| Default | off | off | off | off | Safe local/description review |
| State-only | on | off | off | off | Stage 2 hardware calibration |
| Prepared hold | on | on | off | off | Stage 3–4 supervised hold |
| Policy monitor | on | off | off | on | Output review without actuation |
| Suspended policy | on | on | off | on | Stage 5 supported policy test |
| Custom policy | on | on | on | on | Stage 6 only after all gates pass |

## Completion criteria

The `real.launch.py` path is not considered hardware-ready until:

- all offline and policy-in-loop gates pass;
- state-only hardware calibration passes;
- suspended mode and motor commissioning pass;
- stop/watchdog/fall behavior is demonstrated under supervision;
- policy, gains, default pose, joint order, action scale, and firmware are recorded for the exact deployed artifact;
- the vendor or robot owner approves the commissioning procedure for the specific unit.

## Still required

- Real deployable `.pt` or ONNX exports; the shipped policy paths are currently Git LFS pointers.
- Real policy-in-the-loop MuJoCo or Gazebo rollout with deployment gains.
- Physical joint, ankle-crank, IMU, network/DDS, firmware, E-stop, and fallback tests.
- A completed bench-calibration record and vendor confirmation, especially for ankle crank mappings.
- Vendor-confirmed transport, firmware mode behavior, fall-topic semantics, and watchdog behavior.
- Demonstrated Prepare ramping, zero-velocity hold, supervisor stop, and damping on the actual unit.
- Documented and supervised approval for any nonzero Custom-mode velocity ramp.

A passing ROS launch or repository test is not hardware commissioning approval.
