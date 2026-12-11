// SPDX-License-Identifier: Apache-2.0
// Copyright (c) 2024, Booster Robotics K1 ROS2 Workspace

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <geometry_msgs/msg/twist.hpp>

#include <k1_interfaces/msg/joint_command.hpp>

#include <booster/idl/b1/LowCmd.h>
#include <booster/idl/b1/LowState.h>
#include <booster/idl/b1/MotorCmd.h>
#include <booster/idl/b1/MotorState.h>
#include <booster/idl/b1/FallDownState.h>
#include <booster/robot/b1/b1_api_const.hpp>
#include <booster/robot/b1/b1_loco_api.hpp>
#include <booster/robot/b1/b1_loco_client.hpp>
#include <booster/robot/channel/channel_factory.hpp>
#include <booster/robot/channel/channel_publisher.hpp>
#include <booster/robot/channel/channel_subscriber.hpp>

using namespace std::chrono_literals;
using booster::robot::b1::JointIndexK1;
using booster::robot::b1::kJointCntK1;
using booster::robot::b1::kTopicJointCtrl;
using booster::robot::b1::kTopicLowState;
using booster::robot::b1::kTopicFallDown;

namespace k1_control
{

class SdkBridgeNode : public rclcpp::Node
{
public:
  explicit SdkBridgeNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("sdk_bridge_node", options)
  {
    ns_ = declare_parameter<std::string>("robot_ns", "k1_0");
    sdk_ip_ = declare_parameter<std::string>("sdk_ip", "192.168.1.100");
    control_freq_ = declare_parameter<double>("control_freq", 50.0);
    network_interface_ = declare_parameter<std::string>("network_interface", "wlan0");
    enable_motion_ = declare_parameter<bool>("enable_motion", false);
    allow_custom_ = declare_parameter<bool>("allow_custom", false);
    use_serial_state_ = declare_parameter<bool>("use_serial_state", true);
    use_serial_command_ = declare_parameter<bool>("use_serial_command", true);
    low_state_timeout_ = declare_parameter<double>("low_state_timeout", 0.2);
    command_timeout_ = declare_parameter<double>("command_timeout", 0.5);
    max_joint_velocity_ = declare_parameter<double>("max_joint_velocity", 1.0);
    enable_prepare_ = declare_parameter<bool>("enable_prepare", false);
    commission_forward_limit_ = declare_parameter<double>("commission_forward_limit", 0.0);
    commission_lateral_limit_ = declare_parameter<double>("commission_lateral_limit", 0.0);
    commission_yaw_limit_ = declare_parameter<double>("commission_yaw_limit", 0.0);

    joint_state_pub_ = create_publisher<sensor_msgs::msg::JointState>("/" + ns_ + "/joint_states", 10);
    imu_pub_ = create_publisher<sensor_msgs::msg::Imu>("/" + ns_ + "/imu", 10);
    cmd_vel_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "/" + ns_ + "/cmd_vel", 10,
      [this](const geometry_msgs::msg::Twist::SharedPtr msg) { commissionCmdVelCallback(msg); });
    joint_cmd_sub_ = create_subscription<k1_interfaces::msg::JointCommand>(
      "/" + ns_ + "/joint_commands", 10,
      [this](const k1_interfaces::msg::JointCommand::SharedPtr msg) { jointCmdCallback(msg); });

    bridge_status_pub_ = create_publisher<std_msgs::msg::String>("/" + ns_ + "/bridge_status", 10);
    motion_allowed_pub_ = create_publisher<std_msgs::msg::Bool>("/" + ns_ + "/bridge_motion_allowed", 10);

    booster::robot::ChannelFactory::Instance()->Init(0, network_interface_);
    loco_client_ = std::make_unique<booster::robot::b1::B1LocoClient>();
    low_cmd_pub_ = std::make_shared<booster::robot::ChannelPublisher<booster_interface::msg::LowCmd>>(kTopicJointCtrl);
    low_cmd_pub_->InitChannel();
    low_state_sub_ = std::make_shared<booster::robot::ChannelSubscriber<booster_interface::msg::LowState>>(kTopicLowState);
    low_state_sub_->InitChannel(
      [this](const void * msg) { lowStateCallback(static_cast<const booster_interface::msg::LowState *>(msg)); });
    fall_state_sub_ = std::make_shared<booster::robot::ChannelSubscriber<booster_interface::msg::FallDownState>>(kTopicFallDown);
    fall_state_sub_->InitChannel(
      [this](const void * msg) { fallStateCallback(static_cast<const booster_interface::msg::FallDownState *>(msg)); });

    low_cmd_msg_.cmd_type(use_serial_command_
      ? booster_interface::msg::CmdType::SERIAL
      : booster_interface::msg::CmdType::PARALLEL);
    for (size_t i = 0; i < kJointCntK1; ++i) {
      low_cmd_msg_.motor_cmd().push_back(booster_interface::msg::MotorCmd());
    }

    initJointMapping();
    initSafetyLimits();

    control_dt_ = 1.0 / std::max(control_freq_, 1.0);
    control_timer_ = create_wall_timer(
      std::chrono::duration<double>(control_dt_),
      [this]() { controlLoop(); });
    status_timer_ = create_wall_timer(
      1s, [this]() { publishStatus(); });

    // Safe default: enter Prepare only. Custom must be explicitly enabled.
    if (enable_prepare_) {
      const int32_t rc = loco_client_->ChangeMode(booster::robot::RobotMode::kPrepare);
      RCLCPP_WARN(get_logger(), "Requested Prepare mode (ChangeMode rc=%d)", rc);
    }

    RCLCPP_WARN(get_logger(),
      "SdkBridgeNode ready [ns=%s, motion=%s, custom=%s, serial=%s, freq=%.1f Hz]",
      ns_.c_str(), enable_motion_ ? "enabled" : "disabled",
      allow_custom_ ? "allowed" : "blocked", use_serial_state_ ? "state" : "parallel",
      control_freq_);
  }

  ~SdkBridgeNode() override
  {
    if (loco_client_ && enable_motion_) {
      loco_client_->ChangeMode(booster::robot::RobotMode::kDamping);
    }
  }

private:
  void initJointMapping()
  {
    joint_map_ = {
      {"AAHead_yaw", static_cast<uint8_t>(JointIndexK1::kHeadYaw)},
      {"Head_pitch", static_cast<uint8_t>(JointIndexK1::kHeadPitch)},
      {"ALeft_Shoulder_Pitch", static_cast<uint8_t>(JointIndexK1::kLeftShoulderPitch)},
      {"Left_Shoulder_Roll", static_cast<uint8_t>(JointIndexK1::kLeftShoulderRoll)},
      {"Left_Elbow_Pitch", static_cast<uint8_t>(JointIndexK1::kLeftElbowPitch)},
      {"Left_Elbow_Yaw", static_cast<uint8_t>(JointIndexK1::kLeftElbowYaw)},
      {"ARight_Shoulder_Pitch", static_cast<uint8_t>(JointIndexK1::kRightShoulderPitch)},
      {"Right_Shoulder_Roll", static_cast<uint8_t>(JointIndexK1::kRightShoulderRoll)},
      {"Right_Elbow_Pitch", static_cast<uint8_t>(JointIndexK1::kRightElbowPitch)},
      {"Right_Elbow_Yaw", static_cast<uint8_t>(JointIndexK1::kRightElbowYaw)},
      {"Left_Hip_Pitch", static_cast<uint8_t>(JointIndexK1::kLeftHipPitch)},
      {"Left_Hip_Roll", static_cast<uint8_t>(JointIndexK1::kLeftHipRoll)},
      {"Left_Hip_Yaw", static_cast<uint8_t>(JointIndexK1::kLeftHipYaw)},
      {"Left_Knee_Pitch", static_cast<uint8_t>(JointIndexK1::kLeftKneePitch)},
      {"Left_Ankle_Pitch", static_cast<uint8_t>(JointIndexK1::kCrankUpLeft)},
      {"Left_Ankle_Roll", static_cast<uint8_t>(JointIndexK1::kCrankDownLeft)},
      {"Right_Hip_Pitch", static_cast<uint8_t>(JointIndexK1::kRightHipPitch)},
      {"Right_Hip_Roll", static_cast<uint8_t>(JointIndexK1::kRightHipRoll)},
      {"Right_Hip_Yaw", static_cast<uint8_t>(JointIndexK1::kRightHipYaw)},
      {"Right_Knee_Pitch", static_cast<uint8_t>(JointIndexK1::kRightKneePitch)},
      {"Right_Ankle_Pitch", static_cast<uint8_t>(JointIndexK1::kCrankUpRight)},
      {"Right_Ankle_Roll", static_cast<uint8_t>(JointIndexK1::kCrankDownRight)},
    };

    kp_map_.fill(0.0f);
    kd_map_.fill(0.0f);
    effort_limit_.fill(6.0f);

    const auto set_leg_gains = [this](uint8_t i, float kp, float kd, float effort) {
      kp_map_[i] = kp; kd_map_[i] = kd; effort_limit_[i] = effort;
    };
    set_leg_gains(static_cast<uint8_t>(JointIndexK1::kLeftHipPitch), 100.0f, 2.0f, 30.0f);
    set_leg_gains(static_cast<uint8_t>(JointIndexK1::kLeftHipRoll), 100.0f, 2.0f, 30.0f);
    set_leg_gains(static_cast<uint8_t>(JointIndexK1::kLeftHipYaw), 100.0f, 2.0f, 30.0f);
    set_leg_gains(static_cast<uint8_t>(JointIndexK1::kLeftKneePitch), 100.0f, 2.0f, 30.0f);
    set_leg_gains(static_cast<uint8_t>(JointIndexK1::kCrankUpLeft), 65.0f, 1.0f, 20.0f);
    set_leg_gains(static_cast<uint8_t>(JointIndexK1::kCrankDownLeft), 65.0f, 1.0f, 20.0f);
    set_leg_gains(static_cast<uint8_t>(JointIndexK1::kRightHipPitch), 100.0f, 2.0f, 30.0f);
    set_leg_gains(static_cast<uint8_t>(JointIndexK1::kRightHipRoll), 100.0f, 2.0f, 30.0f);
    set_leg_gains(static_cast<uint8_t>(JointIndexK1::kRightHipYaw), 100.0f, 2.0f, 30.0f);
    set_leg_gains(static_cast<uint8_t>(JointIndexK1::kRightKneePitch), 100.0f, 2.0f, 30.0f);
    set_leg_gains(static_cast<uint8_t>(JointIndexK1::kCrankUpRight), 65.0f, 1.0f, 20.0f);
    set_leg_gains(static_cast<uint8_t>(JointIndexK1::kCrankDownRight), 65.0f, 1.0f, 20.0f);

    for (uint8_t i = 0; i < 10; ++i) {
      kp_map_[i] = 20.0f; kd_map_[i] = 1.0f; effort_limit_[i] = 14.0f;
    }
    kp_map_[static_cast<uint8_t>(JointIndexK1::kHeadYaw)] = 4.0f;
    kd_map_[static_cast<uint8_t>(JointIndexK1::kHeadYaw)] = 1.0f;
    kp_map_[static_cast<uint8_t>(JointIndexK1::kHeadPitch)] = 4.0f;
    kd_map_[static_cast<uint8_t>(JointIndexK1::kHeadPitch)] = 1.0f;

    default_pos_.fill(0.0f);
    last_pos_.fill(0.0f);
    measured_pos_.fill(0.0f);
    measured_vel_.fill(0.0f);
  }

  void initSafetyLimits()
  {
    lower_limit_.fill(-M_PI); upper_limit_.fill(M_PI);
    // K1 policy/URDF-relevant limits; crank indices use joint-task-space limits.
    setLimits(JointIndexK1::kLeftHipPitch, -2.984, 2.199);
    setLimits(JointIndexK1::kLeftHipRoll, -0.383, 1.553);
    setLimits(JointIndexK1::kLeftHipYaw, -1.029, 1.029);
    setLimits(JointIndexK1::kLeftKneePitch, 0.0, 2.216);
    setLimits(JointIndexK1::kCrankUpLeft, -0.872, 0.349);
    setLimits(JointIndexK1::kCrankDownLeft, -0.349, 0.349);
    setLimits(JointIndexK1::kRightHipPitch, -2.984, 2.199);
    setLimits(JointIndexK1::kRightHipRoll, -1.553, 0.383);
    setLimits(JointIndexK1::kRightHipYaw, -1.029, 1.029);
    setLimits(JointIndexK1::kRightKneePitch, 0.0, 2.216);
    setLimits(JointIndexK1::kCrankUpRight, -0.872, 0.349);
    setLimits(JointIndexK1::kCrankDownRight, -0.349, 0.349);
  }

  void setLimits(JointIndexK1 index, float lower, float upper)
  {
    lower_limit_[static_cast<size_t>(index)] = lower;
    upper_limit_[static_cast<size_t>(index)] = upper;
  }

  void commissionCmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    const float vx = static_cast<float>(msg->linear.x);
    const float vy = static_cast<float>(msg->linear.y);
    const float wz = static_cast<float>(msg->angular.z);
    const bool finite = std::isfinite(vx) && std::isfinite(vy) && std::isfinite(wz);
    const bool within = finite
      && std::abs(vx) <= commission_forward_limit_
      && std::abs(vy) <= commission_lateral_limit_
      && std::abs(wz) <= commission_yaw_limit_;
    commission_command_allowed_ = within;
    if (!within) {
      RCLCPP_ERROR(get_logger(),
        "Commission velocity blocked: vx=%.3g vy=%.3g wz=%.3g limits=[%.3g,%.3g,%.3g]",
        vx, vy, wz, commission_forward_limit_, commission_lateral_limit_, commission_yaw_limit_);
    }
  }

  void jointCmdCallback(const k1_interfaces::msg::JointCommand::SharedPtr msg)
  {
    if (msg->joint_names.size() != msg->positions.size()) return;
    std::lock_guard<std::mutex> lock(command_mutex_);
    for (size_t i = 0; i < msg->joint_names.size(); ++i) {
      auto it = joint_map_.find(msg->joint_names[i]);
      if (it == joint_map_.end()) continue;
      float target = static_cast<float>(msg->positions[i]);
      if (!std::isfinite(target)) continue;
      const size_t index = it->second;
      target = std::clamp(target, lower_limit_[index], upper_limit_[index]);
      target_pos_[index] = target;
      has_target_[index] = true;
    }
    command_received_at_ = std::chrono::steady_clock::now();
  }

  static geometry_msgs::msg::Quaternion rpyToQuaternion(float roll, float pitch, float yaw)
  {
    geometry_msgs::msg::Quaternion out;
    const float cr = std::cos(roll * 0.5f), sr = std::sin(roll * 0.5f);
    const float cp = std::cos(pitch * 0.5f), sp = std::sin(pitch * 0.5f);
    const float cy = std::cos(yaw * 0.5f), sy = std::sin(yaw * 0.5f);
    out.w = cr * cp * cy + sr * sp * sy;
    out.x = sr * cp * cy - cr * sp * sy;
    out.y = cr * sp * cy + sr * cp * sy;
    out.z = cr * cp * sy - sr * sp * cy;
    return out;
  }

  void lowStateCallback(const booster_interface::msg::LowState * msg)
  {
    if (!msg) return;
    low_state_received_at_ = std::chrono::steady_clock::now();

    sensor_msgs::msg::JointState js;
    js.header.stamp = now(); js.header.frame_id = "base_link";
    static const std::array<std::string, 22> names = {
      "AAHead_yaw", "Head_pitch", "ALeft_Shoulder_Pitch", "Left_Shoulder_Roll", "Left_Elbow_Pitch", "Left_Elbow_Yaw",
      "ARight_Shoulder_Pitch", "Right_Shoulder_Roll", "Right_Elbow_Pitch", "Right_Elbow_Yaw",
      "Left_Hip_Pitch", "Left_Hip_Roll", "Left_Hip_Yaw", "Left_Knee_Pitch", "Left_Ankle_Pitch", "Left_Ankle_Roll",
      "Right_Hip_Pitch", "Right_Hip_Roll", "Right_Hip_Yaw", "Right_Knee_Pitch", "Right_Ankle_Pitch", "Right_Ankle_Roll"};
    js.name = std::vector<std::string>(names.begin(), names.end());
    js.position.resize(22); js.velocity.resize(22); js.effort.resize(22);

    const auto & states = use_serial_state_
      ? msg->motor_state_serial()
      : msg->motor_state_parallel();
    if (states.size() >= kJointCntK1) {
      for (size_t i = 0; i < kJointCntK1; ++i) {
        js.position[i] = states[i].q(); js.velocity[i] = states[i].dq(); js.effort[i] = states[i].tau_est();
        measured_pos_[i] = states[i].q(); measured_vel_[i] = states[i].dq();
      }
      if (!measured_pose_ready_) {
        std::lock_guard<std::mutex> lock(command_mutex_);
        for (size_t i = 0; i < kJointCntK1; ++i) last_pos_[i] = states[i].q();
        measured_pose_ready_ = true;
      }
    }
    joint_state_pub_->publish(js);

    sensor_msgs::msg::Imu imu;
    imu.header.stamp = now(); imu.header.frame_id = "base_link";
    const auto & imu_state = msg->imu_state();
    const auto & rpy = imu_state.rpy();
    const auto & gyro = imu_state.gyro();
    if (rpy.size() == 3 && gyro.size() == 3) {
      imu.orientation = rpyToQuaternion(rpy[0], rpy[1], rpy[2]);
      imu.angular_velocity.x = gyro[0]; imu.angular_velocity.y = gyro[1]; imu.angular_velocity.z = gyro[2];
      projected_gravity_z_ = -std::cos(rpy[1]) * std::cos(rpy[0]);
    }
    imu_pub_->publish(imu);
  }

  void fallStateCallback(const booster_interface::msg::FallDownState * msg)
  {
    if (!msg) return;
    fall_state_received_at_ = std::chrono::steady_clock::now();
    fall_state_ = static_cast<int>(msg->fall_down_state());
  }

  static std::string modeName(booster::robot::RobotMode mode)
  {
    switch (mode) {
      case booster::robot::RobotMode::kDamping: return "damping";
      case booster::robot::RobotMode::kPrepare: return "prepare";
      case booster::robot::RobotMode::kWalking: return "walking";
      case booster::robot::RobotMode::kCustom: return "custom";
      case booster::robot::RobotMode::kSoccer: return "soccer";
      default: return "unknown";
    }
  }

  static std::string fallName(int state)
  {
    switch (state) {
      case booster_interface::msg::IS_READY: return "ready";
      case booster_interface::msg::IS_FALLING: return "falling";
      case booster_interface::msg::HAS_FALLEN: return "fallen";
      case booster_interface::msg::IS_GETTING_UP: return "getting_up";
      default: return "unknown";
    }
  }

  void publishStatus()
  {
    const auto now = std::chrono::steady_clock::now();
    const bool low_state_fresh = low_state_received_at_.has_value() &&
      now - *low_state_received_at_ <= std::chrono::duration<double>(low_state_timeout_);

    std::string reported_mode = "unknown";
    if (loco_client_) {
      booster::robot::b1::GetStatusResponse status;
      if (loco_client_->GetStatus(status) == 0) {
        reported_mode = modeName(status.current_mode_);
        prepare_confirmed_ = status.current_mode_ == booster::robot::RobotMode::kPrepare;
        if (prepare_confirmed_ && !prepare_ramp_started_at_.has_value()) {
          prepare_ramp_started_at_ = std::chrono::steady_clock::now();
          ramp_start_pos_ = last_pos_;
        }
      }
    }

    const bool motion_allowed = enable_motion_ && low_state_fresh && measured_pose_ready_ &&
      projected_gravity_z_ <= -0.5f && fall_state_ == booster_interface::msg::IS_READY;

    std_msgs::msg::String status_msg;
    status_msg.data = "motion=" + std::string(enable_motion_ ? "enabled" : "disabled")
      + " custom=" + std::string(allow_custom_ ? "allowed" : "blocked")
      + " low_state=" + std::string(low_state_fresh ? "fresh" : "stale")
      + " posture=" + (projected_gravity_z_ <= -0.5f ? std::string("upright") : std::string("tilted") )
      + " fall=" + fallName(fall_state_)
      + " mode=" + reported_mode
      + " prepare=" + std::string(prepare_confirmed_ ? "confirmed" : "unconfirmed");
    bridge_status_pub_->publish(status_msg);

    std_msgs::msg::Bool allowed_msg;
    allowed_msg.data = motion_allowed;
    motion_allowed_pub_->publish(allowed_msg);

    if (!enable_motion_ && !low_state_fresh) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
        "State-only bridge: low_state is stale or unavailable");
    }
  }

  void requestSafeDamping()
  {
    if (!loco_client_ || !enable_motion_) return;
    const int32_t rc = loco_client_->ChangeMode(booster::robot::RobotMode::kDamping);
    RCLCPP_ERROR(get_logger(), "Safety abort: requested Damping (ChangeMode rc=%d)", rc);
  }

  void rampToPreparePose()
  {
    if (!prepare_confirmed_ || !prepare_ramp_started_at_.has_value()) return;
    const auto elapsed = std::chrono::steady_clock::now() - *prepare_ramp_started_at_;
    const float alpha = std::clamp(std::chrono::duration<float>(elapsed).count() / 1.0f, 0.0f, 1.0f);
    for (size_t i = 0; i < kJointCntK1; ++i) {
      last_pos_[i] = ramp_start_pos_[i] * (1.0f - alpha) + prepare_pose_[i] * alpha;
    }
  }

  void publishHold(bool policy_enabled)
  {
    for (size_t i = 0; i < kJointCntK1; ++i) {
      float cmd_pos = policy_enabled && has_target_[i] ? target_pos_[i] : last_pos_[i];
      const float max_delta = static_cast<float>(max_joint_velocity_ * control_dt_);
      const float delta = std::clamp(cmd_pos - last_pos_[i], -max_delta, max_delta);
      const float next_pos = std::clamp(last_pos_[i] + delta,
                                        lower_limit_[i], upper_limit_[i]);
      last_pos_[i] = next_pos;

      low_cmd_msg_.motor_cmd()[i].q(next_pos);
      low_cmd_msg_.motor_cmd()[i].dq(0.0f);
      low_cmd_msg_.motor_cmd()[i].kp(policy_enabled ? kp_map_[i] : 0.0f);
      low_cmd_msg_.motor_cmd()[i].kd(policy_enabled ? kd_map_[i] : 0.0f);
      const float torque = policy_enabled
        ? kp_map_[i] * (next_pos - measured_pos_[i]) - kd_map_[i] * measured_vel_[i]
        : 0.0f;
      low_cmd_msg_.motor_cmd()[i].tau(std::clamp(torque, -effort_limit_[i], effort_limit_[i]));
      low_cmd_msg_.motor_cmd()[i].weight(policy_enabled ? 1.0f : 0.0f);
      low_cmd_msg_.motor_cmd()[i].mode(0x01);
    }
    if (enable_motion_) low_cmd_pub_->Write(&low_cmd_msg_);
  }

  void controlLoop()
  {
    if (!enable_motion_) {
      publishHold(false);
      return;
    }

    const auto now = std::chrono::steady_clock::now();
    const bool low_state_fresh = low_state_received_at_.has_value() &&
      now - *low_state_received_at_ <= std::chrono::duration<double>(low_state_timeout_);

    std::optional<std::chrono::steady_clock::time_point> command_age;
    {
      std::lock_guard<std::mutex> lock(command_mutex_);
      command_age = command_received_at_;
    }
    const bool command_fresh = command_age.has_value() &&
      now - *command_age <= std::chrono::duration<double>(command_timeout_);

    if (!low_state_fresh || !measured_pose_ready_ || !command_fresh || projected_gravity_z_ > -0.5f ||
        (allow_custom_ && !commission_command_allowed_)) {
      publishHold(false);
      requestSafeDamping();
      return;
    }

    if (enable_prepare_) {
      rampToPreparePose();
      if (!prepare_confirmed_ && !allow_custom_) {
        publishHold(false);
        return;
      }
    }

    if (allow_custom_) {
      booster::robot::b1::GetModeResponse response;
      if (loco_client_->GetMode(response) == 0 && response.mode_ != booster::robot::RobotMode::kCustom) {
        loco_client_->ChangeMode(booster::robot::RobotMode::kCustom);
      }
    }

    publishHold(true);
  }

  std::string ns_, sdk_ip_, network_interface_;
  double control_freq_{50.0}, control_dt_{0.02}, low_state_timeout_{0.2}, command_timeout_{0.5};
  double max_joint_velocity_{1.0};
  bool enable_motion_{false}, allow_custom_{false}, use_serial_state_{true}, use_serial_command_{true}, enable_prepare_{false};

  double commission_forward_limit_{0.0}, commission_lateral_limit_{0.0}, commission_yaw_limit_{0.0};
  bool commission_command_allowed_{true};

  rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_state_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr bridge_status_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr motion_allowed_pub_;
  rclcpp::Subscription<k1_interfaces::msg::JointCommand>::SharedPtr joint_cmd_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp::TimerBase::SharedPtr control_timer_;
  rclcpp::TimerBase::SharedPtr status_timer_;

  std::unique_ptr<booster::robot::b1::B1LocoClient> loco_client_;
  std::shared_ptr<booster::robot::ChannelPublisher<booster_interface::msg::LowCmd>> low_cmd_pub_;
  std::shared_ptr<booster::robot::ChannelSubscriber<booster_interface::msg::LowState>> low_state_sub_;
  std::shared_ptr<booster::robot::ChannelSubscriber<booster_interface::msg::FallDownState>> fall_state_sub_;
  booster_interface::msg::LowCmd low_cmd_msg_;

  std::unordered_map<std::string, uint8_t> joint_map_;
  std::array<float, kJointCntK1> target_pos_{}, last_pos_{}, default_pos_{};
  std::array<float, kJointCntK1> measured_pos_{}, measured_vel_{};
  std::array<float, kJointCntK1> kp_map_{}, kd_map_{}, effort_limit_{}, lower_limit_{}, upper_limit_{};
  std::array<bool, kJointCntK1> has_target_{};
  std::mutex command_mutex_;
  std::optional<std::chrono::steady_clock::time_point> low_state_received_at_, command_received_at_;
  std::optional<std::chrono::steady_clock::time_point> fall_state_received_at_;
  bool measured_pose_ready_{false};
  float projected_gravity_z_{-1.0f};
  int fall_state_{booster_interface::msg::IS_READY};

  std::array<float, kJointCntK1> prepare_pose_;
  bool prepare_confirmed_{false};
  std::optional<std::chrono::steady_clock::time_point> prepare_ramp_started_at_;
  std::array<float, kJointCntK1> ramp_start_pos_;
};

}  // namespace k1_control

#include <rclcpp_components/register_node_macro.hpp>
RCLCPP_COMPONENTS_REGISTER_NODE(k1_control::SdkBridgeNode)