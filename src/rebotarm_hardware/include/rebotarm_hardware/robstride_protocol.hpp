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

#include <cstdint>
#include <optional>
#include <string>

#include "rebotarm_hardware/usb2can_serial.hpp"

/**
 * RobStride private CAN protocol (29-bit ids), after motorbridge v0.6.1.
 *
 * id = comm_type << 24 | extra << 8 | node. Host to motor: node is the motor id, extra the
 * host id (the torque in an MIT command). Motor to host: bits 8-15 hold the motor id.
 */
namespace rebotarm_hardware::robstride
{

enum CommType : uint8_t
{
  kGetDeviceId = 0,
  kOperationControl = 1,
  kOperationStatus = 2,
  kEnable = 3,
  kDisable = 4,
  kReadParameter = 17,
  kWriteParameter = 18,
  kActiveReport = 24,
};

constexpr uint16_t kParamRunMode = 0x7005;  // int8
constexpr int8_t kRunModeMit = 0;

// mode_state in a status frame id
constexpr uint8_t kModeReset = 0;
constexpr uint8_t kModeCali = 1;
constexpr uint8_t kModeRun = 2;

struct ModelLimits
{
  double pmax;  // rad, symmetric
  double vmax;  // rad/s, symmetric
  double tmax;  // Nm, symmetric
  double kp_max;
  double kd_max;
};

/// Ranges by model name, "rs-00" .. "rs-06"
std::optional<ModelLimits> model_limits(const std::string & model);

struct Status
{
  uint8_t motor_id{0};
  double position{0.0};
  double velocity{0.0};
  double torque{0.0};
  double temperature{0.0};  // deg C
  uint8_t mode_state{kModeReset};
  uint8_t fault_bits{0};  // see fault_names()
};

struct ParameterReply
{
  uint8_t motor_id{0};
  uint16_t index{0};
  bool rejected{false};
  uint8_t value[4]{};  // little-endian
};

uint32_t ext_id(uint8_t comm_type, uint16_t extra, uint8_t node);
uint8_t comm_type(const CanFrame & frame);
/// Motor id of a motor-to-host frame
uint8_t source_motor(const CanFrame & frame);

CanFrame enable(uint8_t motor_id, uint8_t host_id);
CanFrame disable(uint8_t motor_id, uint8_t host_id, bool clear_fault = false);
CanFrame read_parameter(uint8_t motor_id, uint8_t host_id, uint16_t index);
CanFrame write_parameter_i8(uint8_t motor_id, uint8_t host_id, uint16_t index, int8_t value);
/// MIT command, clamped to the model's ranges
CanFrame operation_control(
  uint8_t motor_id, const ModelLimits & limits, double position, double velocity, double kp,
  double kd, double torque);

/// Decodes status (2) and active report (24) frames
std::optional<Status> parse_status(const CanFrame & frame, const ModelLimits & limits);
std::optional<ParameterReply> parse_parameter_reply(const CanFrame & frame);

int8_t parameter_i8(const ParameterReply & reply);

/// Whole turns [rad] to add to a raw position to bring it into the turn centred on
/// [low, high]: the motors power up knowing their position within one turn only. 0 if the
/// range spans a turn or more.
double turn_offset(double raw_position, double low, double high);

std::string fault_names(uint8_t fault_bits);

}  // namespace rebotarm_hardware::robstride
