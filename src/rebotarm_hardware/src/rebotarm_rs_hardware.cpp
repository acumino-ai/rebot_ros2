// Copyright 2026 Acumino
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "rebotarm_hardware/rebotarm_rs_hardware.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <thread>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "hardware_params.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"

namespace rebotarm_hardware
{

using detail::Params;
using std::chrono::milliseconds;

namespace
{

// Vendor defaults: reBotArm_control_py config/rebotarm_rs.yaml
const std::vector<std::string> kDefaultMotorIds = {"0x01", "0x02", "0x03", "0x04", "0x05", "0x06"};
const std::vector<std::string> kDefaultModels = {"rs-06", "rs-06", "rs-06", "rs-00", "rs-00",
  "rs-00"};
const std::vector<double> kDefaultKp = {50.0, 150.0, 150.0, 50.0, 50.0, 50.0};
const std::vector<double> kDefaultKd = {3.0, 10.0, 10.0, 5.0, 4.0, 4.0};

// [rad] Gripper position control is refused further than this outside open..close
constexpr double kGripperRangeMargin = 0.2;

// Homing follows reBotArm_control_py's safe_home(): minimum jerk over 2 * distance / speed
constexpr double kHomeSpeed = 0.5;  // [rad/s]
constexpr double kHomeBlockedError = 0.08;  // [rad] behind the target: blocked
// The effort integrates the kp term to follow gravity. The range covers gravity's largest
// change on the way home and limits the push against an obstacle.
constexpr double kHomeLoadTime = 0.3;  // [s]
constexpr double kHomeLoadRange = 0.11;  // [rad] worth of kp
constexpr double kLetDownTime = 1.5;  // [s]
constexpr milliseconds kParkPeriod{4};

rclcpp::Logger logger()
{
  return rclcpp::get_logger("RebotArmRSHardware");
}

const char * mode_name(uint8_t mode_state)
{
  switch (mode_state) {
    case robstride::kModeReset: return "DISABLED";
    case robstride::kModeCali: return "CALIBRATING";
    case robstride::kModeRun: return "ENABLED";
    default: return "UNKNOWN";
  }
}

}  // namespace

RebotArmRSHardware::~RebotArmRSHardware()
{
  close_bus();
}

hardware_interface::CallbackReturn RebotArmRSHardware::on_init(
  const hardware_interface::HardwareInfo & info)
{
  if (hardware_interface::SystemInterface::on_init(info) !=
    hardware_interface::CallbackReturn::SUCCESS)
  {
    return hardware_interface::CallbackReturn::ERROR;
  }

  if (info_.joints.size() != kArmDof && info_.joints.size() != kArmDof + 1) {
    RCLCPP_ERROR(
      logger(), "Expected %zu arm joints plus an optional gripper joint, got %zu joints",
      kArmDof, info_.joints.size());
    return hardware_interface::CallbackReturn::ERROR;
  }
  has_gripper_ = info_.joints.size() == kArmDof + 1;

  const std::vector<std::string> known = {
    hardware_interface::HW_IF_POSITION, hardware_interface::HW_IF_VELOCITY,
    hardware_interface::HW_IF_EFFORT};
  for (const auto & joint : info_.joints) {
    for (const auto * interfaces : {&joint.command_interfaces, &joint.state_interfaces}) {
      for (const auto & interface : *interfaces) {
        if (std::find(known.begin(), known.end(), interface.name) == known.end()) {
          RCLCPP_ERROR(
            logger(), "Joint '%s' declares unsupported interface '%s'",
            joint.name.c_str(), interface.name.c_str());
          return hardware_interface::CallbackReturn::ERROR;
        }
      }
    }
  }

  joints_.assign(info_.joints.size(), JointData{});
  if (!parse_parameters()) {
    return hardware_interface::CallbackReturn::ERROR;
  }

  RCLCPP_INFO(
    logger(), "reBot Arm RS on %s, host id 0x%02X, %zu motors%s", serial_port_.c_str(),
    host_id_, motor_configs_.size(), has_gripper_ ? " (with gripper)" : "");
  return hardware_interface::CallbackReturn::SUCCESS;
}

bool RebotArmRSHardware::parse_parameters()
{
  const Params params(info_.hardware_parameters);
  try {
    const auto id = [](const std::string & key, const std::string & text) {
        const unsigned long value = Params::integer(key, text);
        if (value < 1 || value > 0xFF) {
          throw std::invalid_argument("parameter '" + key + "' must be 1..255: '" + text + "'");
        }
        return static_cast<uint8_t>(value);
      };
    const auto motor = [&](const std::string & key, const std::string & id_text,
        const std::string & model) {
        const auto limits = robstride::model_limits(model);
        if (!limits) {
          throw std::invalid_argument("unknown RobStride model '" + model + "'");
        }
        return MotorConfig{id(key, id_text), model, *limits};
      };

    serial_port_ = params.string("serial_port", "/dev/ttyACM0");
    baud_ = static_cast<uint32_t>(Params::integer("baud", params.string("baud", "921600")));
    host_id_ = id("host_id", params.string("host_id", "0xFD"));
    mode_switch_timeout_ms_ = static_cast<uint32_t>(
      Params::integer("mode_switch_timeout_ms", params.string("mode_switch_timeout_ms", "1000")));
    feedback_timeout_ = std::chrono::nanoseconds(
      static_cast<int64_t>(params.number("feedback_timeout_ms", 100.0) * 1e6));

    const auto motor_ids = params.list("motor_ids", kDefaultMotorIds);
    const auto models = params.list("motor_models", kDefaultModels);
    if (motor_ids.size() != kArmDof || models.size() != kArmDof) {
      throw std::invalid_argument("motor_ids and motor_models need 6 entries each");
    }

    motor_configs_.clear();
    for (size_t i = 0; i < kArmDof; ++i) {
      motor_configs_.push_back(motor("motor_ids", motor_ids[i], models[i]));
      const std::string n = std::to_string(i + 1);
      joints_[i].kp = params.number("kp" + n, kDefaultKp[i]);
      joints_[i].kd = params.number("kd" + n, kDefaultKd[i]);
    }
    kd_float_ = params.number("kd_float", 1.0);
    if (kd_float_ < 0.0) {
      throw std::invalid_argument("kd_float must be non-negative");
    }
    const std::string home = params.string("home_on_deactivate", "false");
    home_on_deactivate_ = home == "true" || home == "True";
    if (!home_on_deactivate_ && home != "false" && home != "False") {
      throw std::invalid_argument("home_on_deactivate must be true or false: '" + home + "'");
    }

    if (has_gripper_) {
      motor_configs_.push_back(
        motor(
          "gripper_motor_id", params.string("gripper_motor_id", "0x07"),
          params.string("gripper_motor_model", "rs-00")));
      joints_[kArmDof].kp = params.number("kp_hand", 50.0);
      joints_[kArmDof].kd = params.number("kd_hand", 4.0);
      gripper_open_motor_position_ = params.number("gripper_open_motor_position", 5.0);
      gripper_close_motor_position_ = params.number("gripper_close_motor_position", 0.0);
      gripper_travel_ = params.number("gripper_travel", 0.05);
      if (gripper_open_motor_position_ == gripper_close_motor_position_ || gripper_travel_ <= 0.0) {
        throw std::invalid_argument(
                "gripper open/close motor positions must differ and gripper_travel must be > 0");
      }
    }

    for (size_t i = 0; i < motor_configs_.size(); ++i) {
      for (size_t j = 0; j < i; ++j) {
        if (motor_configs_[i].motor_id == motor_configs_[j].motor_id) {
          throw std::invalid_argument("motor ids must be unique");
        }
      }
    }
    for (const auto & joint : joints_) {
      if (joint.kp < 0.0 || joint.kd < 0.0) {
        throw std::invalid_argument("MIT gains must be non-negative");
      }
    }
  } catch (const std::exception & e) {
    RCLCPP_ERROR(logger(), "Invalid hardware parameters: %s", e.what());
    return false;
  }
  return true;
}

hardware_interface::CallbackReturn RebotArmRSHardware::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  if (!open_bus()) {
    return hardware_interface::CallbackReturn::ERROR;
  }
  if (!wait_for_states(milliseconds(500), std::nullopt)) {
    close_bus();
    return hardware_interface::CallbackReturn::ERROR;
  }
  update_states(false);
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn RebotArmRSHardware::on_cleanup(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  close_bus();
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn RebotArmRSHardware::on_shutdown(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  disable_motors();
  close_bus();
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn RebotArmRSHardware::on_error(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  active_ = false;
  commanding_ = false;
  disable_motors();
  close_bus();
  return hardware_interface::CallbackReturn::SUCCESS;
}

bool RebotArmRSHardware::open_bus()
{
  std::string error;
  if (!bus_.open(serial_port_, baud_, error)) {
    RCLCPP_ERROR(
      logger(), "Cannot open the USB2CAN board %s: %s", serial_port_.c_str(), error.c_str());
    return false;
  }
  feedback_.assign(motor_configs_.size(), MotorFeedback{});
  gripper_turn_offset_.reset();
  return true;
}

void RebotArmRSHardware::close_bus()
{
  bus_.close();
}

void RebotArmRSHardware::disable_motors()
{
  if (!bus_.is_open()) {
    return;
  }
  for (const auto & config : motor_configs_) {
    if (!bus_.send(robstride::disable(config.motor_id, host_id_))) {
      RCLCPP_WARN(logger(), "Disabling motor 0x%02X failed: bus write error", config.motor_id);
    }
  }
}

bool RebotArmRSHardware::drain_bus()
{
  rx_frames_.clear();
  if (!bus_.receive(rx_frames_)) {
    RCLCPP_ERROR(logger(), "Reading the USB2CAN board %s failed", serial_port_.c_str());
    return false;
  }
  const auto now = std::chrono::steady_clock::now();
  for (const CanFrame & frame : rx_frames_) {
    const uint8_t source = robstride::source_motor(frame);
    for (size_t i = 0; i < motor_configs_.size(); ++i) {
      if (motor_configs_[i].motor_id != source) {
        continue;
      }
      if (auto status = robstride::parse_status(frame, motor_configs_[i].limits)) {
        if (is_gripper(i)) {
          if (!gripper_turn_offset_) {
            gripper_turn_offset_ = robstride::turn_offset(
              status->position,
              std::min(gripper_open_motor_position_, gripper_close_motor_position_),
              std::max(gripper_open_motor_position_, gripper_close_motor_position_));
            RCLCPP_INFO(
              logger(), "Gripper motor reads %.3f rad, taken as %.3f rad (%+.0f turns)",
              status->position, status->position + *gripper_turn_offset_,
              *gripper_turn_offset_ / (2.0 * 3.14159265358979323846));
          }
          status->position += *gripper_turn_offset_;
        }
        feedback_[i].status = *status;
        feedback_[i].stamp = now;
      }
      break;
    }
  }
  return true;
}

void RebotArmRSHardware::request_states()
{
  for (const auto & config : motor_configs_) {
    bus_.send(robstride::disable(config.motor_id, host_id_));
  }
}

bool RebotArmRSHardware::wait_for_states(
  milliseconds timeout, std::optional<uint8_t> mode_state)
{
  const auto start = std::chrono::steady_clock::now();
  const auto deadline = start + timeout;
  while (true) {
    if (!drain_bus()) {
      return false;
    }
    bool all_ready = true;
    for (const auto & feedback : feedback_) {
      if (!feedback.status || feedback.stamp < start ||
        (mode_state && feedback.status->mode_state != *mode_state))
      {
        all_ready = false;
      }
    }
    if (all_ready) {
      return true;
    }
    if (std::chrono::steady_clock::now() >= deadline) {
      for (size_t i = 0; i < motor_configs_.size(); ++i) {
        const auto & feedback = feedback_[i];
        const bool fresh = feedback.status && feedback.stamp >= start;
        RCLCPP_ERROR(
          logger(), "Motor 0x%02X: %s", motor_configs_[i].motor_id,
          fresh ? mode_name(feedback.status->mode_state) : "no feedback (powered and wired?)");
      }
      const std::string expected = mode_state ? std::string(" ") + mode_name(*mode_state) : "";
      RCLCPP_ERROR(
        logger(), "Not every motor reported%s within %lld ms", expected.c_str(),
        static_cast<long long>(timeout.count()));
      return false;
    }
    if (!mode_state) {
      request_states();
    } else if (*mode_state == robstride::kModeRun) {
      // A zero-gain MIT command: no torque, answered with a status frame
      for (const auto & config : motor_configs_) {
        bus_.send(robstride::operation_control(config.motor_id, config.limits, 0, 0, 0, 0, 0));
      }
    }
    std::this_thread::sleep_for(milliseconds(10));
  }
}

std::optional<robstride::ParameterReply> RebotArmRSHardware::read_parameter(
  size_t motor, uint16_t index, milliseconds timeout)
{
  const uint8_t motor_id = motor_configs_[motor].motor_id;
  if (!bus_.send(robstride::read_parameter(motor_id, host_id_, index))) {
    return std::nullopt;
  }
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (std::chrono::steady_clock::now() < deadline) {
    std::this_thread::sleep_for(milliseconds(2));
    if (!drain_bus()) {
      return std::nullopt;
    }
    for (const CanFrame & frame : rx_frames_) {
      const auto reply = robstride::parse_parameter_reply(frame);
      if (reply && reply->motor_id == motor_id && reply->index == index) {
        return reply;
      }
    }
  }
  return std::nullopt;
}

bool RebotArmRSHardware::ensure_mit_mode(size_t motor)
{
  const uint8_t motor_id = motor_configs_[motor].motor_id;
  const auto deadline = std::chrono::steady_clock::now() + milliseconds(mode_switch_timeout_ms_);
  bool written = false;
  while (std::chrono::steady_clock::now() < deadline) {
    const auto reply = read_parameter(motor, robstride::kParamRunMode, milliseconds(100));
    if (reply && !reply->rejected && robstride::parameter_i8(*reply) == robstride::kRunModeMit) {
      if (written) {
        RCLCPP_INFO(logger(), "Motor 0x%02X switched to MIT mode", motor_id);
      }
      return true;
    }
    if (reply && !reply->rejected) {
      // Some firmware ignores run_mode writes while enabled
      bus_.send(robstride::disable(motor_id, host_id_));
      std::this_thread::sleep_for(milliseconds(60));
      bus_.send(
        robstride::write_parameter_i8(
          motor_id, host_id_, robstride::kParamRunMode, robstride::kRunModeMit));
      written = true;
      std::this_thread::sleep_for(milliseconds(30));
    }
  }
  RCLCPP_ERROR(
    logger(), "Motor 0x%02X did not switch to MIT mode (powered and wired?)", motor_id);
  return false;
}

hardware_interface::CallbackReturn RebotArmRSHardware::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  active_ = false;
  commanding_ = false;
  if (!bus_.is_open() && !open_bus()) {
    return hardware_interface::CallbackReturn::ERROR;
  }

  for (size_t i = 0; i < motor_configs_.size(); ++i) {
    if (!ensure_mit_mode(i)) {
      disable_motors();
      return hardware_interface::CallbackReturn::ERROR;
    }
  }
  for (const auto & config : motor_configs_) {
    if (!bus_.send(robstride::enable(config.motor_id, host_id_))) {
      RCLCPP_ERROR(logger(), "Enabling motor 0x%02X failed: bus write error", config.motor_id);
      disable_motors();
      return hardware_interface::CallbackReturn::ERROR;
    }
  }
  if (!wait_for_states(milliseconds(1000), robstride::kModeRun) || !update_states(true)) {
    disable_motors();
    return hardware_interface::CallbackReturn::ERROR;
  }

  hold_current_position();
  for (auto & joint : joints_) {
    joint.position_claimed = false;
    joint.velocity_claimed = false;
  }
  active_ = true;
  RCLCPP_INFO(logger(), "reBot Arm RS activated");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn RebotArmRSHardware::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  active_ = false;
  if (home_on_deactivate_ && commanding_) {
    park();
  }
  commanding_ = false;
  disable_motors();
  RCLCPP_INFO(logger(), "reBot Arm RS deactivated (motors disabled)");
  return hardware_interface::CallbackReturn::SUCCESS;
}

bool RebotArmRSHardware::park_step(
  const std::vector<double> & position, const std::vector<double> & velocity, bool stiff,
  const std::vector<double> & effort, double effort_scale)
{
  const auto next = std::chrono::steady_clock::now() + kParkPeriod;
  if (!drain_bus() || !update_states(true)) {
    return false;
  }
  for (size_t i = 0; i < motor_configs_.size(); ++i) {
    const MotorConfig & config = motor_configs_[i];
    const JointData & joint = joints_[i];
    const CanFrame frame = is_gripper(i) ?
      robstride::operation_control(
      config.motor_id, config.limits,
      feedback_[i].status->position - gripper_turn_offset_.value_or(0.0), 0.0, joint.kp,
      joint.kd, 0.0) :
      robstride::operation_control(
      config.motor_id, config.limits, position[i], velocity[i], stiff ? joint.kp : 0.0,
      joint.kd, effort_scale * effort[i]);
    if (!bus_.send(frame)) {
      RCLCPP_ERROR(
        logger(), "MIT command to motor 0x%02X failed: bus write error", config.motor_id);
      return false;
    }
  }
  std::this_thread::sleep_until(next);
  return true;
}

void RebotArmRSHardware::park()
{
  using seconds = std::chrono::duration<double>;
  if (!drain_bus() || !update_states(true)) {
    return;
  }

  // Without a gravity model, start from the load the controllers last carried
  const auto start = std::chrono::steady_clock::now();
  std::vector<double> from(kArmDof), effort(kArmDof, 0.0), target(kArmDof), velocity(kArmDof);
  double distance = 0.0;
  for (size_t i = 0; i < kArmDof; ++i) {
    from[i] = joints_[i].position;
    distance = std::max(distance, std::abs(from[i]));
    if (start - joints_[i].held_effort_stamp < milliseconds(250)) {
      effort[i] = joints_[i].held_effort;
    }
  }

  const std::vector<double> first_effort = effort;
  const double load_gain = seconds(kParkPeriod).count() / kHomeLoadTime;

  const double duration = std::max(0.5, 2.0 * distance / kHomeSpeed);
  RCLCPP_INFO(logger(), "Returning home in %.1f s before disabling the motors", duration);
  bool blocked = false;
  for (double s = 0.0; s < 1.0 && !blocked; ) {
    s = std::min(1.0, seconds(std::chrono::steady_clock::now() - start).count() / duration);
    const double done = s * s * s * (10.0 - 15.0 * s + 6.0 * s * s);
    const double rate = 30.0 * s * s * (1.0 - s) * (1.0 - s) / duration;
    for (size_t i = 0; i < kArmDof; ++i) {
      target[i] = from[i] * (1.0 - done);
      velocity[i] = -from[i] * rate;
    }
    if (!park_step(target, velocity, true, effort, 1.0)) {
      return;
    }
    for (size_t i = 0; i < kArmDof; ++i) {
      const double error = target[i] - joints_[i].position;
      const double range = kHomeLoadRange * joints_[i].kp;
      effort[i] = std::clamp(
        effort[i] + load_gain * joints_[i].kp * error, first_effort[i] - range,
        first_effort[i] + range);
      if (std::abs(error) > kHomeBlockedError) {
        RCLCPP_WARN(
          logger(), "Homing stopped: joint %zu is held up at %.2f rad. Letting the arm down here",
          i + 1, joints_[i].position);
        blocked = true;
        break;
      }
    }
  }

  // Fade the effort out against the full damping
  std::fill(velocity.begin(), velocity.end(), 0.0);
  const auto let_down = std::chrono::steady_clock::now();
  for (double s = 0.0; s < 1.0; ) {
    s = std::min(1.0, seconds(std::chrono::steady_clock::now() - let_down).count() / kLetDownTime);
    if (!park_step(target, velocity, false, effort, 1.0 - s)) {
      return;
    }
  }
}

bool RebotArmRSHardware::update_states(bool strict)
{
  bool ok = true;
  const auto now = std::chrono::steady_clock::now();
  for (size_t i = 0; i < motor_configs_.size(); ++i) {
    const MotorFeedback & feedback = feedback_[i];
    const uint8_t motor_id = motor_configs_[i].motor_id;
    if (!feedback.status) {
      if (strict) {
        RCLCPP_ERROR(logger(), "No state from motor 0x%02X", motor_id);
        return false;
      }
      ok = false;
      continue;
    }
    const robstride::Status & status = *feedback.status;
    if (strict && status.fault_bits != 0) {
      RCLCPP_ERROR(
        logger(), "Motor 0x%02X fault: %s", motor_id,
        robstride::fault_names(status.fault_bits).c_str());
      return false;
    }
    if (strict && status.mode_state != robstride::kModeRun) {
      RCLCPP_ERROR(
        logger(), "Motor 0x%02X left the run state: %s", motor_id, mode_name(status.mode_state));
      return false;
    }
    if (strict && now - feedback.stamp > feedback_timeout_) {
      RCLCPP_ERROR(
        logger(), "Motor 0x%02X feedback is %.1f ms old", motor_id,
        std::chrono::duration<double, std::milli>(now - feedback.stamp).count());
      return false;
    }

    JointData & joint = joints_[i];
    if (is_gripper(i)) {
      const double span = gripper_open_motor_position_ - gripper_close_motor_position_;
      joint.position = gripper_motor_to_joint(status.position);
      joint.velocity = status.velocity / span * gripper_travel_;
      joint.effort = status.torque;  // motor torque [Nm], not finger force
    } else {
      joint.position = status.position;
      joint.velocity = status.velocity;
      joint.effort = status.torque;
    }
  }
  return ok;
}

void RebotArmRSHardware::hold_current_position()
{
  for (auto & joint : joints_) {
    joint.position_command = joint.position;
    joint.velocity_command = 0.0;
    joint.effort_command = 0.0;
  }
}

double RebotArmRSHardware::gripper_motor_to_joint(double motor_position) const
{
  const double ratio = (motor_position - gripper_close_motor_position_) /
    (gripper_open_motor_position_ - gripper_close_motor_position_);
  return std::clamp(ratio, 0.0, 1.0) * gripper_travel_;
}

bool RebotArmRSHardware::gripper_in_range(double motor_position) const
{
  const double low = std::min(gripper_open_motor_position_, gripper_close_motor_position_);
  const double high = std::max(gripper_open_motor_position_, gripper_close_motor_position_);
  return motor_position >= low - kGripperRangeMargin &&
         motor_position <= high + kGripperRangeMargin;
}

double RebotArmRSHardware::gripper_joint_to_motor(double joint_position) const
{
  const double ratio = std::clamp(joint_position / gripper_travel_, 0.0, 1.0);
  return gripper_close_motor_position_ +
         ratio * (gripper_open_motor_position_ - gripper_close_motor_position_);
}

std::vector<hardware_interface::StateInterface>
RebotArmRSHardware::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> interfaces;
  for (size_t i = 0; i < info_.joints.size(); ++i) {
    const auto & joint = info_.joints[i];
    for (const auto & interface : joint.state_interfaces) {
      double * value = &joints_[i].position;
      if (interface.name == hardware_interface::HW_IF_VELOCITY) {
        value = &joints_[i].velocity;
      } else if (interface.name == hardware_interface::HW_IF_EFFORT) {
        value = &joints_[i].effort;
      }
      interfaces.emplace_back(joint.name, interface.name, value);
    }
  }
  return interfaces;
}

std::vector<hardware_interface::CommandInterface>
RebotArmRSHardware::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> interfaces;
  for (size_t i = 0; i < info_.joints.size(); ++i) {
    const auto & joint = info_.joints[i];
    for (const auto & interface : joint.command_interfaces) {
      double * value = &joints_[i].position_command;
      if (interface.name == hardware_interface::HW_IF_VELOCITY) {
        value = &joints_[i].velocity_command;
      } else if (interface.name == hardware_interface::HW_IF_EFFORT) {
        value = &joints_[i].effort_command;
      }
      interfaces.emplace_back(joint.name, interface.name, value);
    }
  }
  return interfaces;
}

hardware_interface::return_type RebotArmRSHardware::prepare_command_mode_switch(
  const std::vector<std::string> & start_interfaces,
  const std::vector<std::string> & /*stop_interfaces*/)
{
  if (!has_gripper_) {
    return hardware_interface::return_type::OK;
  }
  const std::string gripper_position =
    info_.joints[kArmDof].name + "/" + hardware_interface::HW_IF_POSITION;
  if (std::find(start_interfaces.begin(), start_interfaces.end(), gripper_position) ==
    start_interfaces.end())
  {
    return hardware_interface::return_type::OK;
  }
  const auto & status = feedback_[kArmDof].status;
  if (status && !gripper_in_range(status->position)) {
    RCLCPP_ERROR(
      logger(), "Gripper motor is at %.3f rad, outside its calibrated range %.3f (closed) .. "
      "%.3f (open): fix gripper_close/open_motor_position before commanding the gripper",
      status->position, gripper_close_motor_position_, gripper_open_motor_position_);
    return hardware_interface::return_type::ERROR;
  }
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type RebotArmRSHardware::perform_command_mode_switch(
  const std::vector<std::string> & start_interfaces,
  const std::vector<std::string> & stop_interfaces)
{
  for (size_t i = 0; i < info_.joints.size(); ++i) {
    const std::string & name = info_.joints[i].name;
    const std::string position = name + "/" + hardware_interface::HW_IF_POSITION;
    const std::string velocity = name + "/" + hardware_interface::HW_IF_VELOCITY;
    const std::string effort = name + "/" + hardware_interface::HW_IF_EFFORT;
    JointData & joint = joints_[i];

    for (const auto & interface : stop_interfaces) {
      if (interface == position) {
        joint.position_claimed = false;
      } else if (interface == velocity) {
        joint.velocity_command = 0.0;
        joint.velocity_claimed = false;
      } else if (interface == effort) {
        joint.effort_command = 0.0;
      }
    }
    for (const auto & interface : start_interfaces) {
      if (interface == position) {
        joint.position_command = joint.position;  // no jump on hand-over
        joint.position_claimed = true;
      } else if (interface == velocity) {
        joint.velocity_claimed = true;
      }
    }
  }
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type RebotArmRSHardware::read(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  if (!drain_bus()) {
    return hardware_interface::return_type::ERROR;
  }
  if (!commanding_) {
    // The request is a DISABLE: never send it once active
    if (!active_) {
      request_states();
    }
    update_states(false);
    return hardware_interface::return_type::OK;
  }
  return update_states(true) ? hardware_interface::return_type::OK :
         hardware_interface::return_type::ERROR;
}

hardware_interface::return_type RebotArmRSHardware::write(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  if (!active_) {
    return hardware_interface::return_type::OK;
  }
  for (size_t i = 0; i < motor_configs_.size(); ++i) {
    JointData & joint = joints_[i];
    if (!joint.position_claimed || !std::isfinite(joint.position_command)) {
      joint.position_command = joint.position;
    }
    const double velocity = std::isfinite(joint.velocity_command) ? joint.velocity_command : 0.0;
    const double effort = std::isfinite(joint.effort_command) ? joint.effort_command : 0.0;
    if (effort != 0.0) {
      joint.held_effort = effort;
      joint.held_effort_stamp = std::chrono::steady_clock::now();
    }
    const double kp = joint.position_claimed ? joint.kp : 0.0;
    const double kd = joint.position_claimed || joint.velocity_claimed ? joint.kd : kd_float_;

    const MotorConfig & config = motor_configs_[i];
    // Hold an unclaimed gripper by its motor position: the joint reading is clamped
    const auto & status = feedback_[i].status;
    const double gripper_target = joint.position_claimed || !status ?
      gripper_joint_to_motor(joint.position_command) : status->position;
    const CanFrame frame = is_gripper(i) ?
      robstride::operation_control(
      config.motor_id, config.limits, gripper_target - gripper_turn_offset_.value_or(0.0), 0.0,
      joint.kp, joint.kd, 0.0) :
      robstride::operation_control(
      config.motor_id, config.limits, joint.position_command, velocity, kp, kd, effort);
    if (!bus_.send(frame)) {
      RCLCPP_ERROR(
        logger(), "MIT command to motor 0x%02X failed: bus write error", config.motor_id);
      return hardware_interface::return_type::ERROR;
    }
  }
  commanding_ = true;
  return hardware_interface::return_type::OK;
}

}  // namespace rebotarm_hardware

PLUGINLIB_EXPORT_CLASS(
  rebotarm_hardware::RebotArmRSHardware, hardware_interface::SystemInterface)
