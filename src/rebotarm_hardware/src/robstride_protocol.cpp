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

#include "rebotarm_hardware/robstride_protocol.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <unordered_map>

namespace rebotarm_hardware::robstride
{

namespace
{

constexpr double kFourPi = 4.0 * 3.14159265358979323846;
constexpr double kHalfScale = 32767.0;
constexpr double kFullScale = 65535.0;

// pmax, vmax, tmax, kp_max, kd_max
const std::unordered_map<std::string, ModelLimits> kModels = {
  {"rs-00", {kFourPi, 33.0, 14.0, 500.0, 5.0}},
  {"rs-01", {kFourPi, 44.0, 17.0, 500.0, 5.0}},
  {"rs-02", {kFourPi, 44.0, 17.0, 500.0, 5.0}},
  {"rs-03", {kFourPi, 20.0, 60.0, 5000.0, 100.0}},
  {"rs-04", {kFourPi, 15.0, 120.0, 5000.0, 100.0}},
  {"rs-05", {kFourPi, 50.0, 5.5, 500.0, 5.0}},
  {"rs-06", {kFourPi, 50.0, 36.0, 5000.0, 100.0}},
};

CanFrame make_frame(uint8_t type, uint16_t extra, uint8_t node)
{
  CanFrame frame;
  frame.id = ext_id(type, extra, node);
  frame.extended = true;
  frame.dlc = 8;
  return frame;
}

uint16_t to_u16_symmetric(double value, double max)
{
  const double clamped = std::clamp(value, -max, max);
  return static_cast<uint16_t>((clamped / max + 1.0) * kHalfScale);
}

uint16_t to_u16_positive(double value, double max)
{
  return static_cast<uint16_t>(std::clamp(value, 0.0, max) / max * kFullScale);
}

double from_u16_symmetric(uint16_t raw, double max)
{
  return (static_cast<double>(raw) / kHalfScale - 1.0) * max;
}

uint16_t be16(const uint8_t * bytes)
{
  return static_cast<uint16_t>((bytes[0] << 8) | bytes[1]);
}

void put_be16(uint8_t * out, uint16_t value)
{
  out[0] = static_cast<uint8_t>(value >> 8);
  out[1] = static_cast<uint8_t>(value);
}

}  // namespace

std::optional<ModelLimits> model_limits(const std::string & model)
{
  const auto it = kModels.find(model);
  if (it == kModels.end()) {
    return std::nullopt;
  }
  return it->second;
}

uint32_t ext_id(uint8_t type, uint16_t extra, uint8_t node)
{
  return (static_cast<uint32_t>(type & 0x1F) << 24) | (static_cast<uint32_t>(extra) << 8) | node;
}

uint8_t comm_type(const CanFrame & frame)
{
  return static_cast<uint8_t>((frame.id >> 24) & 0x1F);
}

uint8_t source_motor(const CanFrame & frame)
{
  return static_cast<uint8_t>((frame.id >> 8) & 0xFF);
}

CanFrame enable(uint8_t motor_id, uint8_t host_id)
{
  return make_frame(kEnable, host_id, motor_id);
}

CanFrame disable(uint8_t motor_id, uint8_t host_id, bool clear_fault)
{
  CanFrame frame = make_frame(kDisable, host_id, motor_id);
  frame.data[0] = clear_fault ? 1 : 0;
  return frame;
}

CanFrame read_parameter(uint8_t motor_id, uint8_t host_id, uint16_t index)
{
  CanFrame frame = make_frame(kReadParameter, host_id, motor_id);
  frame.data[0] = static_cast<uint8_t>(index);
  frame.data[1] = static_cast<uint8_t>(index >> 8);
  return frame;
}

CanFrame write_parameter_i8(uint8_t motor_id, uint8_t host_id, uint16_t index, int8_t value)
{
  CanFrame frame = make_frame(kWriteParameter, host_id, motor_id);
  frame.data[0] = static_cast<uint8_t>(index);
  frame.data[1] = static_cast<uint8_t>(index >> 8);
  frame.data[4] = static_cast<uint8_t>(value);
  return frame;
}

CanFrame operation_control(
  uint8_t motor_id, const ModelLimits & limits, double position, double velocity, double kp,
  double kd, double torque)
{
  CanFrame frame = make_frame(
    kOperationControl, to_u16_symmetric(torque, limits.tmax), motor_id);
  put_be16(&frame.data[0], to_u16_symmetric(position, limits.pmax));
  put_be16(&frame.data[2], to_u16_symmetric(velocity, limits.vmax));
  put_be16(&frame.data[4], to_u16_positive(kp, limits.kp_max));
  put_be16(&frame.data[6], to_u16_positive(kd, limits.kd_max));
  return frame;
}

std::optional<Status> parse_status(const CanFrame & frame, const ModelLimits & limits)
{
  const uint8_t type = comm_type(frame);
  if (!frame.extended || frame.dlc < 8 || (type != kOperationStatus && type != kActiveReport)) {
    return std::nullopt;
  }
  // The firmware-version reply also arrives as type 2
  if (frame.data[0] == 0x00 && frame.data[1] == 0xC4 && frame.data[2] == 0x56) {
    return std::nullopt;
  }
  Status status;
  status.motor_id = source_motor(frame);
  status.position = from_u16_symmetric(be16(&frame.data[0]), limits.pmax);
  status.velocity = from_u16_symmetric(be16(&frame.data[2]), limits.vmax);
  status.torque = from_u16_symmetric(be16(&frame.data[4]), limits.tmax);
  status.temperature = be16(&frame.data[6]) * 0.1;
  status.mode_state = static_cast<uint8_t>((frame.id >> 22) & 0x3);
  status.fault_bits = static_cast<uint8_t>((frame.id >> 16) & 0x3F);
  return status;
}

std::optional<ParameterReply> parse_parameter_reply(const CanFrame & frame)
{
  if (!frame.extended || frame.dlc < 8 || comm_type(frame) != kReadParameter) {
    return std::nullopt;
  }
  ParameterReply reply;
  reply.motor_id = source_motor(frame);
  reply.rejected = ((frame.id >> 16) & 0xFF) != 0;
  reply.index = static_cast<uint16_t>(frame.data[0] | (frame.data[1] << 8));
  std::memcpy(reply.value, &frame.data[4], 4);
  return reply;
}

int8_t parameter_i8(const ParameterReply & reply)
{
  return static_cast<int8_t>(reply.value[0]);
}

double turn_offset(double raw_position, double low, double high)
{
  constexpr double kTurn = 2.0 * 3.14159265358979323846;
  const double gap = kTurn - (high - low);
  if (gap <= 0.0) {
    return 0.0;
  }
  const double start = low - gap / 2.0;
  return kTurn * std::ceil((start - raw_position) / kTurn);
}

std::string fault_names(uint8_t fault_bits)
{
  static const char * const kNames[] = {
    "undervoltage", "overcurrent", "overtemperature", "magnetic encoder fault", "stall",
    "uncalibrated"};
  std::string names;
  for (int i = 0; i < 6; ++i) {
    if (fault_bits & (1 << i)) {
      names += names.empty() ? "" : ", ";
      names += kNames[i];
    }
  }
  return names;
}

}  // namespace rebotarm_hardware::robstride
