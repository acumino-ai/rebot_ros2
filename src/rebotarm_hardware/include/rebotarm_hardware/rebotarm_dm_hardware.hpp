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
#include <string>
#include <vector>

#include "hardware_interface/handle.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/macros.hpp"
#include "rclcpp_lifecycle/state.hpp"

// Opaque motorbridge handles (motor_abi.h)
struct MotorController;
struct MotorHandle;

namespace rebotarm_hardware
{

/**
 * ros2_control system for the reBot Arm B601-DM: six Damiao arm motors plus an
 * optional gripper motor on the Damiao USB2CAN serial bridge, driven through the
 * motorbridge C ABI in MIT mode.
 *
 * Each cycle every motor gets tau = kp (q_cmd - q) + kd (dq_cmd - dq) + tau_cmd.
 * While a joint's position interface is unclaimed its q_cmd tracks the measured
 * position, so the kp term vanishes and only damping plus the effort command
 * remain (gravity compensation / hand guiding).
 *
 * Joints, in ros2_control order: joint1..joint6, then optionally the gripper
 * joint (prismatic, metres of finger travel).
 */
class RebotArmDMHardware : public hardware_interface::SystemInterface
{
public:
  RCLCPP_SHARED_PTR_DEFINITIONS(RebotArmDMHardware)

  ~RebotArmDMHardware() override;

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
    uint16_t motor_id;
    uint16_t feedback_id;
    std::string model;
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
  };

  bool parse_parameters();
  bool open_bus();
  void close_bus();
  void disable_motors();
  bool wait_for_feedback(std::chrono::milliseconds timeout);
  bool update_states(bool strict);
  void hold_current_position();

  bool is_gripper(size_t index) const {return has_gripper_ && index == kArmDof;}
  double gripper_motor_to_joint(double motor_position) const;
  double gripper_joint_to_motor(double joint_position) const;

  // Configuration
  std::string serial_port_;
  uint32_t baud_{921600};
  std::vector<MotorConfig> motor_configs_;
  bool has_gripper_{false};
  double gripper_open_motor_position_{-5.0};
  double gripper_close_motor_position_{0.0};
  double gripper_travel_{0.05};
  uint32_t mode_switch_timeout_ms_{1000};
  uint64_t feedback_timeout_ns_{100'000'000};

  // motorbridge
  MotorController * controller_{nullptr};
  std::vector<MotorHandle *> motors_;

  // Damiao motors only answer commands or explicit feedback requests, so until
  // the first MIT command goes out read() requests feedback itself and does not
  // treat missing or stale state as an error.
  bool active_{false};
  bool commanding_{false};

  // Per joint, in info_.joints order
  std::vector<JointData> joints_;
};

}  // namespace rebotarm_hardware
