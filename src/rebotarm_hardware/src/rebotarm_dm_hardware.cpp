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

#include "rebotarm_hardware/rebotarm_dm_hardware.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>
#include <stdexcept>
#include <thread>
#include <unordered_map>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "motor_abi.h"
#include "pluginlib/class_list_macros.hpp"
#include "rclcpp/rclcpp.hpp"

namespace rebotarm_hardware
{

namespace
{

constexpr uint32_t kModeMit = 1;
// Damiao feedback status nibble: 0 disabled, 1 enabled, 0x8..0xE faults.
constexpr uint8_t kStatusEnabled = 0x1;
constexpr uint8_t kFirstFaultStatus = 0x8;

// reBotArm_control_py config/rebotarm_dm.yaml
const std::vector<std::string> kDefaultMotorIds = {"0x01", "0x02", "0x03", "0x04", "0x05", "0x06"};
const std::vector<std::string> kDefaultFeedbackIds = {"0x11", "0x12", "0x13", "0x14", "0x15",
  "0x16"};
const std::vector<std::string> kDefaultModels = {"4340P", "4340P", "4340P", "4310", "4310", "4310"};
const std::vector<double> kDefaultKp = {120.0, 120.0, 120.0, 18.0, 18.0, 18.0};
const std::vector<double> kDefaultKd = {8.0, 8.0, 8.0, 2.0, 2.0, 2.0};

rclcpp::Logger logger()
{
  return rclcpp::get_logger("RebotArmDMHardware");
}

std::string last_error()
{
  const char * message = motor_last_error_message();
  return message ? std::string(message) : std::string("unknown error");
}

const char * status_name(uint8_t status)
{
  switch (status) {
    case 0x0: return "DISABLED";
    case 0x1: return "ENABLED";
    case 0x8: return "OVER_VOLTAGE";
    case 0x9: return "UNDER_VOLTAGE";
    case 0xA: return "OVER_CURRENT";
    case 0xB: return "MOS_OVER_TEMP";
    case 0xC: return "ROTOR_OVER_TEMP";
    case 0xD: return "LOST_COMM";
    case 0xE: return "OVERLOAD";
    default: return "UNKNOWN";
  }
}

std::vector<std::string> split(const std::string & text)
{
  std::string normalized = text;
  std::replace(normalized.begin(), normalized.end(), ',', ' ');
  std::istringstream stream(normalized);
  std::vector<std::string> items;
  for (std::string item; stream >> item; ) {
    items.push_back(item);
  }
  return items;
}

class Params
{
public:
  explicit Params(const std::unordered_map<std::string, std::string> & params)
  : params_(params) {}

  std::string string(const std::string & key, const std::string & fallback) const
  {
    const auto it = params_.find(key);
    return it == params_.end() ? fallback : it->second;
  }

  std::vector<std::string> list(const std::string & key, const std::vector<std::string> & fallback)
  const
  {
    const auto it = params_.find(key);
    return it == params_.end() ? fallback : split(it->second);
  }

  double number(const std::string & key, double fallback) const
  {
    const auto it = params_.find(key);
    if (it == params_.end()) {
      return fallback;
    }
    try {
      size_t used = 0;
      const double value = std::stod(it->second, &used);
      if (used != it->second.size() || !std::isfinite(value)) {
        throw std::invalid_argument(it->second);
      }
      return value;
    } catch (const std::exception &) {
      throw std::invalid_argument("parameter '" + key + "' is not a number: '" + it->second + "'");
    }
  }

  static unsigned long integer(const std::string & key, const std::string & text)
  {
    try {
      size_t used = 0;
      const unsigned long value = std::stoul(text, &used, 0);  // accepts 0x11 and 17
      if (used != text.size()) {
        throw std::invalid_argument(text);
      }
      return value;
    } catch (const std::exception &) {
      throw std::invalid_argument("parameter '" + key + "' is not an integer: '" + text + "'");
    }
  }

private:
  const std::unordered_map<std::string, std::string> & params_;
};

}  // namespace

RebotArmDMHardware::~RebotArmDMHardware()
{
  close_bus();
}

hardware_interface::CallbackReturn RebotArmDMHardware::on_init(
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
    logger(), "reBot Arm DM on %s @ %u baud, %zu motors%s", serial_port_.c_str(), baud_,
    motor_configs_.size(), has_gripper_ ? " (with gripper)" : "");
  return hardware_interface::CallbackReturn::SUCCESS;
}

bool RebotArmDMHardware::parse_parameters()
{
  const Params params(info_.hardware_parameters);
  try {
    serial_port_ = params.string("serial_port", "/dev/ttyACM0");
    baud_ = static_cast<uint32_t>(Params::integer("baud", params.string("baud", "921600")));
    mode_switch_timeout_ms_ = static_cast<uint32_t>(
      Params::integer("mode_switch_timeout_ms", params.string("mode_switch_timeout_ms", "1000")));
    feedback_timeout_ns_ = static_cast<uint64_t>(
      params.number("feedback_timeout_ms", 100.0) * 1e6);

    const auto motor_ids = params.list("motor_ids", kDefaultMotorIds);
    const auto feedback_ids = params.list("feedback_ids", kDefaultFeedbackIds);
    const auto models = params.list("motor_models", kDefaultModels);
    if (motor_ids.size() != kArmDof || feedback_ids.size() != kArmDof ||
      models.size() != kArmDof)
    {
      throw std::invalid_argument("motor_ids, feedback_ids and motor_models need 6 entries each");
    }

    motor_configs_.clear();
    for (size_t i = 0; i < kArmDof; ++i) {
      motor_configs_.push_back(
      {
        static_cast<uint16_t>(Params::integer("motor_ids", motor_ids[i])),
        static_cast<uint16_t>(Params::integer("feedback_ids", feedback_ids[i])),
        models[i]});
      const std::string n = std::to_string(i + 1);
      joints_[i].kp = params.number("kp" + n, kDefaultKp[i]);
      joints_[i].kd = params.number("kd" + n, kDefaultKd[i]);
    }

    if (has_gripper_) {
      motor_configs_.push_back(
      {
        static_cast<uint16_t>(
          Params::integer("gripper_motor_id", params.string("gripper_motor_id", "0x07"))),
        static_cast<uint16_t>(
          Params::integer("gripper_feedback_id", params.string("gripper_feedback_id", "0x17"))),
        params.string("gripper_motor_model", "4310")});
      joints_[kArmDof].kp = params.number("kp_hand", 8.0);
      joints_[kArmDof].kd = params.number("kd_hand", 1.0);
      gripper_open_motor_position_ = params.number("gripper_open_motor_position", -5.0);
      gripper_close_motor_position_ = params.number("gripper_close_motor_position", 0.0);
      gripper_travel_ = params.number("gripper_travel", 0.05);
      if (gripper_open_motor_position_ == gripper_close_motor_position_ || gripper_travel_ <= 0.0) {
        throw std::invalid_argument(
                "gripper open/close motor positions must differ and gripper_travel must be > 0");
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

hardware_interface::CallbackReturn RebotArmDMHardware::on_configure(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  return open_bus() ? hardware_interface::CallbackReturn::SUCCESS :
         hardware_interface::CallbackReturn::ERROR;
}

hardware_interface::CallbackReturn RebotArmDMHardware::on_cleanup(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  close_bus();
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn RebotArmDMHardware::on_shutdown(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  disable_motors();
  close_bus();
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn RebotArmDMHardware::on_error(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  active_ = false;
  commanding_ = false;
  disable_motors();
  close_bus();
  return hardware_interface::CallbackReturn::SUCCESS;
}

bool RebotArmDMHardware::open_bus()
{
  close_bus();
  controller_ = motor_controller_new_dm_serial(serial_port_.c_str(), baud_);
  if (controller_ == nullptr) {
    RCLCPP_ERROR(
      logger(), "Cannot open Damiao serial bridge %s: %s", serial_port_.c_str(),
      last_error().c_str());
    return false;
  }
  for (const auto & config : motor_configs_) {
    MotorHandle * motor = motor_controller_add_damiao_motor(
      controller_, config.motor_id, config.feedback_id, config.model.c_str());
    if (motor == nullptr) {
      RCLCPP_ERROR(
        logger(), "Cannot add Damiao motor 0x%02X (%s): %s", config.motor_id,
        config.model.c_str(), last_error().c_str());
      close_bus();
      return false;
    }
    motors_.push_back(motor);
  }
  return true;
}

void RebotArmDMHardware::close_bus()
{
  for (MotorHandle * motor : motors_) {
    motor_handle_free(motor);
  }
  motors_.clear();
  if (controller_ != nullptr) {
    motor_controller_shutdown(controller_);
    motor_controller_free(controller_);
    controller_ = nullptr;
  }
}

void RebotArmDMHardware::disable_motors()
{
  for (size_t i = 0; i < motors_.size(); ++i) {
    if (motor_handle_disable(motors_[i]) != 0) {
      RCLCPP_WARN(
        logger(), "Disabling motor 0x%02X failed: %s", motor_configs_[i].motor_id,
        last_error().c_str());
    }
  }
}

hardware_interface::CallbackReturn RebotArmDMHardware::on_activate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  active_ = false;
  commanding_ = false;
  if (controller_ == nullptr && !open_bus()) {
    return hardware_interface::CallbackReturn::ERROR;
  }

  // Switch to MIT while still disabled, then enable: an enabled motor in MIT
  // mode outputs no torque until the first write() commands a hold.
  for (size_t i = 0; i < motors_.size(); ++i) {
    motor_handle_clear_error(motors_[i]);
    if (motor_handle_ensure_mode(motors_[i], kModeMit, mode_switch_timeout_ms_) != 0) {
      RCLCPP_ERROR(
        logger(), "Motor 0x%02X did not switch to MIT mode (powered and wired?): %s",
        motor_configs_[i].motor_id, last_error().c_str());
      disable_motors();
      return hardware_interface::CallbackReturn::ERROR;
    }
  }
  for (size_t i = 0; i < motors_.size(); ++i) {
    if (motor_handle_enable(motors_[i]) != 0) {
      RCLCPP_ERROR(
        logger(), "Enabling motor 0x%02X failed: %s", motor_configs_[i].motor_id,
        last_error().c_str());
      disable_motors();
      return hardware_interface::CallbackReturn::ERROR;
    }
  }

  if (!wait_for_feedback(std::chrono::milliseconds(1000))) {
    disable_motors();
    return hardware_interface::CallbackReturn::ERROR;
  }

  hold_current_position();
  for (auto & joint : joints_) {
    joint.position_claimed = false;
  }
  active_ = true;
  RCLCPP_INFO(logger(), "reBot Arm DM activated");
  return hardware_interface::CallbackReturn::SUCCESS;
}

hardware_interface::CallbackReturn RebotArmDMHardware::on_deactivate(
  const rclcpp_lifecycle::State & /*previous_state*/)
{
  // The DM motors have no brakes: the arm goes limp once disabled.
  active_ = false;
  commanding_ = false;
  disable_motors();
  RCLCPP_INFO(logger(), "reBot Arm DM deactivated (motors disabled)");
  return hardware_interface::CallbackReturn::SUCCESS;
}

bool RebotArmDMHardware::wait_for_feedback(std::chrono::milliseconds timeout)
{
  const auto deadline = std::chrono::steady_clock::now() + timeout;
  while (true) {
    bool all_ready = true;
    for (size_t i = 0; i < motors_.size(); ++i) {
      MotorState state{};
      if (motor_handle_request_feedback(motors_[i]) != 0 ||
        motor_handle_get_state(motors_[i], &state) != 0 ||
        state.has_value == 0 || state.status_code != kStatusEnabled)
      {
        all_ready = false;
      }
    }
    if (all_ready) {
      return update_states(false);
    }
    if (std::chrono::steady_clock::now() >= deadline) {
      for (size_t i = 0; i < motors_.size(); ++i) {
        MotorState state{};
        const bool has_state = motor_handle_get_state(motors_[i], &state) == 0 &&
          state.has_value != 0;
        RCLCPP_ERROR(
          logger(), "Motor 0x%02X: %s", motor_configs_[i].motor_id,
          has_state ? status_name(state.status_code) : "no feedback");
      }
      RCLCPP_ERROR(logger(), "Not every motor reported ENABLED within %lld ms",
        static_cast<long long>(timeout.count()));
      return false;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
}

bool RebotArmDMHardware::update_states(bool strict)
{
  bool ok = true;
  for (size_t i = 0; i < motors_.size(); ++i) {
    MotorState state{};
    MotorStateMetadata metadata{};
    if (motor_handle_get_state_snapshot(motors_[i], &state, &metadata) != 0 ||
      state.has_value == 0)
    {
      if (strict) {
        RCLCPP_ERROR(
          logger(), "No state from motor 0x%02X: %s", motor_configs_[i].motor_id,
          last_error().c_str());
        return false;
      }
      ok = false;
      continue;
    }
    if (strict && state.status_code >= kFirstFaultStatus) {
      RCLCPP_ERROR(
        logger(), "Motor 0x%02X fault: %s", motor_configs_[i].motor_id,
        status_name(state.status_code));
      return false;
    }
    if (strict && metadata.feedback_age_ns > feedback_timeout_ns_) {
      RCLCPP_ERROR(
        logger(), "Motor 0x%02X feedback is %.1f ms old", motor_configs_[i].motor_id,
        static_cast<double>(metadata.feedback_age_ns) * 1e-6);
      return false;
    }

    JointData & joint = joints_[i];
    if (is_gripper(i)) {
      const double span = gripper_open_motor_position_ - gripper_close_motor_position_;
      joint.position = gripper_motor_to_joint(state.pos);
      joint.velocity = static_cast<double>(state.vel) / span * gripper_travel_;
      joint.effort = state.torq;  // motor torque [Nm], not finger force
    } else {
      joint.position = state.pos;
      joint.velocity = state.vel;
      joint.effort = state.torq;
    }
  }
  return ok;
}

void RebotArmDMHardware::hold_current_position()
{
  for (auto & joint : joints_) {
    joint.position_command = joint.position;
    joint.velocity_command = 0.0;
    joint.effort_command = 0.0;
  }
}

double RebotArmDMHardware::gripper_motor_to_joint(double motor_position) const
{
  const double ratio = (motor_position - gripper_close_motor_position_) /
    (gripper_open_motor_position_ - gripper_close_motor_position_);
  return std::clamp(ratio, 0.0, 1.0) * gripper_travel_;
}

double RebotArmDMHardware::gripper_joint_to_motor(double joint_position) const
{
  const double ratio = std::clamp(joint_position / gripper_travel_, 0.0, 1.0);
  return gripper_close_motor_position_ +
         ratio * (gripper_open_motor_position_ - gripper_close_motor_position_);
}

std::vector<hardware_interface::StateInterface>
RebotArmDMHardware::export_state_interfaces()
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
RebotArmDMHardware::export_command_interfaces()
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

hardware_interface::return_type RebotArmDMHardware::perform_command_mode_switch(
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
      } else if (interface == effort) {
        joint.effort_command = 0.0;
      }
    }
    for (const auto & interface : start_interfaces) {
      if (interface == position) {
        joint.position_command = joint.position;  // no jump on hand-over
        joint.position_claimed = true;
      }
    }
  }
  return hardware_interface::return_type::OK;
}

hardware_interface::return_type RebotArmDMHardware::read(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  if (!commanding_) {
    // Nothing is being commanded, so nothing makes the motors reply: ask them.
    for (MotorHandle * motor : motors_) {
      motor_handle_request_feedback(motor);
    }
    update_states(false);
    return hardware_interface::return_type::OK;
  }
  return update_states(true) ? hardware_interface::return_type::OK :
         hardware_interface::return_type::ERROR;
}

hardware_interface::return_type RebotArmDMHardware::write(
  const rclcpp::Time & /*time*/, const rclcpp::Duration & /*period*/)
{
  if (!active_) {
    return hardware_interface::return_type::OK;
  }
  for (size_t i = 0; i < motors_.size(); ++i) {
    JointData & joint = joints_[i];
    // Unclaimed (or not yet written) position commands track the measurement.
    if (!joint.position_claimed || !std::isfinite(joint.position_command)) {
      joint.position_command = joint.position;
    }
    const double velocity = std::isfinite(joint.velocity_command) ? joint.velocity_command : 0.0;
    const double effort = std::isfinite(joint.effort_command) ? joint.effort_command : 0.0;

    int32_t result = 0;
    if (is_gripper(i)) {
      result = motor_handle_send_mit(
        motors_[i], static_cast<float>(gripper_joint_to_motor(joint.position_command)), 0.0f,
        static_cast<float>(joint.kp), static_cast<float>(joint.kd), 0.0f);
    } else {
      result = motor_handle_send_mit(
        motors_[i], static_cast<float>(joint.position_command), static_cast<float>(velocity),
        static_cast<float>(joint.kp), static_cast<float>(joint.kd), static_cast<float>(effort));
    }
    if (result != 0) {
      RCLCPP_ERROR(
        logger(), "MIT command to motor 0x%02X failed: %s", motor_configs_[i].motor_id,
        last_error().c_str());
      return hardware_interface::return_type::ERROR;
    }
  }
  commanding_ = true;
  return hardware_interface::return_type::OK;
}

}  // namespace rebotarm_hardware

PLUGINLIB_EXPORT_CLASS(
  rebotarm_hardware::RebotArmDMHardware, hardware_interface::SystemInterface)
