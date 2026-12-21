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

// USB2CAN framing and RobStride protocol, against frames captured from real motors

#include <gtest/gtest.h>

#include <cmath>
#include <cstring>
#include <vector>

#include "rebotarm_hardware/robstride_protocol.hpp"
#include "rebotarm_hardware/usb2can_serial.hpp"

namespace
{

using rebotarm_hardware::CanFrame;
using rebotarm_hardware::Usb2CanSerial;
namespace robstride = rebotarm_hardware::robstride;

constexpr double kPi = 3.14159265358979323846;

CanFrame ext_frame(uint32_t id, std::vector<uint8_t> data)
{
  CanFrame frame;
  frame.id = id;
  frame.extended = true;
  frame.dlc = 8;
  data.resize(8, 0);
  std::memcpy(frame.data.data(), data.data(), 8);
  return frame;
}

const robstride::ModelLimits & rs06()
{
  static const auto limits = *robstride::model_limits("rs-06");
  return limits;
}

TEST(Usb2CanSerial, EncodesAnExtendedFrameForwardOnly)
{
  CanFrame frame = ext_frame(0x0000FD01, {1, 2, 3, 4, 5, 6, 7, 8});
  const auto bytes = Usb2CanSerial::encode(frame);
  const std::vector<uint8_t> expected = {
    0x55, 0xAA, 0x1E, 0x03, 0x01, 0x00, 0x00, 0x00, 0x0A, 0x00, 0x00, 0x00, 0x01, 0x01, 0xFD,
    0x00, 0x00, 0x00, 0x08, 0x00, 0x00, 1, 2, 3, 4, 5, 6, 7, 8, 0x00};
  EXPECT_EQ(std::vector<uint8_t>(bytes.begin(), bytes.end()), expected);
}

TEST(Usb2CanSerial, DecodesReceivedFramesAndSkipsGarbageAndSendReports)
{
  std::vector<uint8_t> buffer = {
    0x00, 0x55,  // garbage
    // send-status report (cmd 0x12): dropped
    0xAA, 0x12, 0x48, 0x01, 0xFD, 0x00, 0x00, 0, 0, 0, 0, 0, 0, 0, 0, 0x55,
    // device-id reply from motor 1, captured on the arm
    0xAA, 0x11, 0x48, 0xFE, 0x01, 0x00, 0x00, 0x4B, 0x0D, 0x30, 0x20, 0xA0, 0x13, 0x33, 0x11, 0x55,
    // start of the next frame
    0xAA, 0x11, 0x48};
  std::vector<CanFrame> frames;
  Usb2CanSerial::decode(buffer, frames);
  ASSERT_EQ(frames.size(), 1u);
  EXPECT_EQ(frames[0].id, 0x000001FEu);
  EXPECT_TRUE(frames[0].extended);
  EXPECT_EQ(frames[0].dlc, 8);
  EXPECT_EQ(frames[0].data[0], 0x4B);
  EXPECT_EQ(frames[0].data[7], 0x11);
  EXPECT_EQ(robstride::comm_type(frames[0]), robstride::kGetDeviceId);
  EXPECT_EQ(robstride::source_motor(frames[0]), 1);
  EXPECT_EQ(buffer, (std::vector<uint8_t>{0xAA, 0x11, 0x48}));
}

TEST(Robstride, KnowsTheArmModels)
{
  EXPECT_TRUE(robstride::model_limits("rs-00"));
  EXPECT_TRUE(robstride::model_limits("rs-06"));
  EXPECT_FALSE(robstride::model_limits("4310"));
  EXPECT_DOUBLE_EQ(rs06().tmax, 36.0);
}

TEST(Robstride, BuildsHostCommands)
{
  EXPECT_EQ(robstride::enable(1, 0xFD).id, 0x0300FD01u);
  const CanFrame disable = robstride::disable(7, 0xFD);
  EXPECT_EQ(disable.id, 0x0400FD07u);
  EXPECT_EQ(disable.data[0], 0);
  EXPECT_EQ(robstride::disable(7, 0xFD, true).data[0], 1);

  const CanFrame read = robstride::read_parameter(2, 0xFD, robstride::kParamRunMode);
  EXPECT_EQ(read.id, 0x1100FD02u);
  EXPECT_EQ(read.data[0], 0x05);
  EXPECT_EQ(read.data[1], 0x70);

  const CanFrame write = robstride::write_parameter_i8(3, 0xFD, robstride::kParamRunMode, 0);
  EXPECT_EQ(write.id, 0x1200FD03u);
  EXPECT_EQ(write.data[0], 0x05);
  EXPECT_EQ(write.data[1], 0x70);
  EXPECT_EQ(write.data[4], 0);
  for (const CanFrame & frame : {read, write}) {
    EXPECT_TRUE(frame.extended);
    EXPECT_EQ(frame.dlc, 8);
  }
}

TEST(Robstride, EncodesMitCommands)
{
  const CanFrame frame = robstride::operation_control(1, rs06(), 0.0, 0.0, 2500.0, 50.0, 0.0);
  // Torque 0 -> 0x7FFF in the id, no host id
  EXPECT_EQ(frame.id, 0x017FFF01u);
  const std::vector<uint8_t> expected = {0x7F, 0xFF, 0x7F, 0xFF, 0x7F, 0xFF, 0x7F, 0xFF};
  EXPECT_EQ(std::vector<uint8_t>(frame.data.begin(), frame.data.end()), expected);

  // Out-of-range values clamp
  const CanFrame clamped = robstride::operation_control(1, rs06(), 100.0, -100.0, 1e6, -1.0, 100.0);
  EXPECT_EQ((clamped.id >> 8) & 0xFFFF, 0xFFFEu);
  EXPECT_EQ(clamped.data[0], 0xFF);
  EXPECT_EQ(clamped.data[1], 0xFE);
  EXPECT_EQ(clamped.data[2], 0x00);
  EXPECT_EQ(clamped.data[3], 0x00);
  EXPECT_EQ(clamped.data[4], 0xFF);
  EXPECT_EQ(clamped.data[5], 0xFF);
  EXPECT_EQ(clamped.data[6], 0x00);
  EXPECT_EQ(clamped.data[7], 0x00);
}

TEST(Robstride, DecodesAnActiveReport)
{
  // motorbridge hardware capture: motor 2, host 0xFD, 29.0 C, disabled
  const CanFrame frame = ext_frame(0x180002FD, {0x80, 0x03, 0x7F, 0xC7, 0x7F, 0xFF, 0x01, 0x22});
  const auto status = robstride::parse_status(frame, rs06());
  ASSERT_TRUE(status);
  EXPECT_EQ(status->motor_id, 2);
  EXPECT_NEAR(status->position, (32771.0 / 32767.0 - 1.0) * 4 * kPi, 1e-9);
  EXPECT_NEAR(status->velocity, (32711.0 / 32767.0 - 1.0) * 50.0, 1e-9);
  EXPECT_NEAR(status->torque, 0.0, 1e-9);
  EXPECT_NEAR(status->temperature, 29.0, 1e-9);
  EXPECT_EQ(status->mode_state, robstride::kModeReset);
  EXPECT_EQ(status->fault_bits, 0);
}

TEST(Robstride, DecodesModeAndFaultsOfAStatusFrame)
{
  // type 2, run mode, undervoltage and overtemperature, motor 5, host 0xFD
  const uint32_t id = (2u << 24) | (2u << 22) | (1u << 16) | (1u << 18) | (5u << 8) | 0xFD;
  const CanFrame frame = ext_frame(id, {0x7F, 0xFF, 0x7F, 0xFF, 0x7F, 0xFF, 0x00, 0x00});
  const auto status = robstride::parse_status(frame, rs06());
  ASSERT_TRUE(status);
  EXPECT_EQ(status->motor_id, 5);
  EXPECT_EQ(status->mode_state, robstride::kModeRun);
  EXPECT_EQ(robstride::fault_names(status->fault_bits), "undervoltage, overtemperature");
}

TEST(Robstride, IgnoresTheVersionReplyAndOtherTypes)
{
  EXPECT_FALSE(
    robstride::parse_status(
      ext_frame(0x020015FD, {0x00, 0xC4, 0x56, 0x00, 0x03, 0x01, 0x29, 0x07}), rs06()));
  EXPECT_FALSE(
    robstride::parse_status(
      ext_frame(0x000001FE, {0x4B, 0x0D, 0x30, 0x20, 0xA0, 0x13, 0x33, 0x11}), rs06()));
}

TEST(Robstride, RoundTripsMitPositionThroughAStatusFrame)
{
  for (const double position : {-3.0, -0.5, 0.0, 0.25, 2.8}) {
    const CanFrame command = robstride::operation_control(4, rs06(), position, 0, 0, 0, 0);
    const CanFrame reply = ext_frame(
      (2u << 24) | (4u << 8) | 0xFD,
      {command.data[0], command.data[1], 0x7F, 0xFF, 0x7F, 0xFF, 0, 0});
    const auto status = robstride::parse_status(reply, rs06());
    ASSERT_TRUE(status);
    EXPECT_NEAR(status->position, position, 4 * kPi / 32767.0);
  }
}

TEST(Robstride, UnwrapsTheGripperByWholeTurns)
{
  const double turn = 2 * kPi;
  // Readings of a real gripper after power-up
  EXPECT_NEAR(-6.279 + robstride::turn_offset(-6.279, 0.0, 5.0), 0.004, 1e-3);  // closed
  EXPECT_NEAR(-1.159 + robstride::turn_offset(-1.159, 0.0, 5.0), 5.124, 1e-3);  // open
  EXPECT_DOUBLE_EQ(robstride::turn_offset(0.0, 0.0, 5.0), 0.0);
  EXPECT_DOUBLE_EQ(robstride::turn_offset(5.0, 0.0, 5.0), 0.0);
  EXPECT_DOUBLE_EQ(robstride::turn_offset(-5.0 - turn, -5.0, 0.0), turn);
  // A range of a turn or more cannot be unwrapped
  EXPECT_DOUBLE_EQ(robstride::turn_offset(-6.0, 0.0, 7.0), 0.0);
}

TEST(Robstride, DecodesParameterReplies)
{
  const auto reply = robstride::parse_parameter_reply(
    ext_frame((17u << 24) | (1u << 8) | 0xFD, {0x05, 0x70, 0x00, 0x00, 0x02, 0x00, 0x00, 0x00}));
  ASSERT_TRUE(reply);
  EXPECT_EQ(reply->motor_id, 1);
  EXPECT_EQ(reply->index, robstride::kParamRunMode);
  EXPECT_FALSE(reply->rejected);
  EXPECT_EQ(robstride::parameter_i8(*reply), 2);

  const CanFrame rejected = ext_frame((17u << 24) | (1u << 16) | (1u << 8) | 0xFD, {});
  EXPECT_TRUE(robstride::parse_parameter_reply(rejected)->rejected);
}

}  // namespace
