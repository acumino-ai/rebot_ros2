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

#pragma once

#include <chrono>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp_lifecycle/state.hpp"
#include "rebotarm_hardware/robstride_protocol.hpp"
#include "rebotarm_hardware/usb2can_serial.hpp"

namespace rebotarm_hardware
{

/**
 * ros2_control system for the reBot Arm B601-RS: six RobStride motors plus an optional
 * gripper motor behind a USB2CAN serial board, in MIT mode.
 *
 * tau = kp (q_cmd - q) + kd (dq_cmd - dq) + tau_cmd. An arm joint with neither its position
 * nor its velocity interface claimed floats: kp = 0, kd = kd_float.
 *
 * The motors have no brakes. With home_on_deactivate the arm returns to its rest pose (all
 * joints 0) before they are disabled; the path is not checked for obstacles.
 *
 * Joints: joint1..joint6, then optionally the gripper (metres of finger travel).
 */
class RebotArmRSHardware : public hardware_interface::SystemInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(RebotArmRSHardware)

  ~RebotArmRSHardware() override;

  hardware_interface::CallbackReturn on_init(
    const hardware_interface::HardwareInfo & info) override;

  hardware_interface::CallbackReturn on_configure(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_cleanup(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_shutdown(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_activate(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_deactivate(
    const rclcpp_lifecycle::State & previous_state) override;

  hardware_interface::CallbackReturn on_error(
    const rclcpp_lifecycle::State & previous_state) override;

  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;

  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  hardware_interface::return_type prepare_command_mode_switch(
    const std::vector<std::string> & start_interfaces,
    const std::vector<std::string> & stop_interfaces) override;

  hardware_interface::return_type perform_command_mode_switch(
    const std::vector<std::string> & start_interfaces,
    const std::vector<std::string> & stop_interfaces) override;

  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  static constexpr size_t kArmDof = 6;

  struct MotorConfig
  {
    uint8_t motor_id;
    std::string model;
    robstride::ModelLimits limits;
  };

  struct MotorFeedback
  {
    std::optional<robstride::Status> status;
    std::chrono::steady_clock::time_point stamp{};
  };

  struct JointData
  {
    double kp{0.0};
    double kd{0.0};
    double position{0.0};
    double velocity{0.0};
    double effort{0.0};
    double position_command{0.0};
    double velocity_command{0.0};
    double effort_command{0.0};
    bool position_claimed{false};
    bool velocity_claimed{false};
    // Last non-zero effort command: the gravity load when homing starts
    double held_effort{0.0};
    std::chrono::steady_clock::time_point held_effort_stamp{};
  };

  bool parse_parameters();
  bool open_bus();
  void close_bus();
  void disable_motors();

  /// Records the status frames received so far.
  bool drain_bus();
  /// Polls disabled motors by sending DISABLE, which they answer with a status frame.
  void request_states();
  /// Waits until every motor has reported, in mode_state if given.
  bool wait_for_states(std::chrono::milliseconds timeout, std::optional<uint8_t> mode_state);
  std::optional<robstride::ParameterReply> read_parameter(
    size_t motor, uint16_t index, std::chrono::milliseconds timeout);
  bool ensure_mit_mode(size_t motor);
  bool update_states(bool strict);
  void hold_current_position();

  /// Moves the arm home, or until something blocks it, then fades the effort out.
  void park();
  /// One control cycle of park(); false on any error.
  bool park_step(
    const std::vector<double> & position, const std::vector<double> & velocity, bool stiff,
    const std::vector<double> & effort, double effort_scale);

  bool is_gripper(size_t index) const {return has_gripper_ && index == kArmDof;}
  double gripper_motor_to_joint(double motor_position) const;
  bool gripper_in_range(double motor_position) const;
  double gripper_joint_to_motor(double joint_position) const;

  std::string serial_port_;
  uint32_t baud_{921600};
  uint8_t host_id_{0xFD};
  std::vector<MotorConfig> motor_configs_;
  bool has_gripper_{false};
  double gripper_open_motor_position_{5.0};
  double gripper_close_motor_position_{0.0};
  double gripper_travel_{0.05};
  double kd_float_{1.0};
  bool home_on_deactivate_{false};
  uint32_t mode_switch_timeout_ms_{1000};
  std::chrono::nanoseconds feedback_timeout_{std::chrono::milliseconds(100)};

  Usb2CanSerial bus_;
  std::vector<CanFrame> rx_frames_;
  std::vector<MotorFeedback> feedback_;  // per motor, in motor_configs_ order
  // See robstride::turn_offset; set by the first status after the bus opens
  std::optional<double> gripper_turn_offset_;

  bool active_{false};
  bool commanding_{false};  // MIT commands are going out, so fresh feedback is expected

  std::vector<JointData> joints_;  // in info_.joints order
};

}  // namespace rebotarm_hardware
