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

// Plugin export, parameter parsing and exported interfaces

#include <gtest/gtest.h>

#include <memory>
#include <string>
#include <vector>

#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "pluginlib/class_loader.hpp"

namespace
{

using hardware_interface::CallbackReturn;

hardware_interface::InterfaceInfo interface(const std::string & name)
{
  hardware_interface::InterfaceInfo info;
  info.name = name;
  return info;
}

hardware_interface::ComponentInfo arm_joint(const std::string & name)
{
  hardware_interface::ComponentInfo joint;
  joint.name = name;
  joint.type = "joint";
  joint.command_interfaces = {interface("position"), interface("velocity"), interface("effort")};
  joint.state_interfaces = {interface("position"), interface("velocity"), interface("effort")};
  return joint;
}

hardware_interface::HardwareInfo make_info(bool gripper)
{
  hardware_interface::HardwareInfo info;
  info.name = "RebotArmRS";
  info.type = "system";
  info.hardware_parameters["serial_port"] = "/dev/ttyACM9";
  for (int i = 1; i <= 6; ++i) {
    info.joints.push_back(arm_joint("arm_right/joint" + std::to_string(i)));
  }
  if (gripper) {
    hardware_interface::ComponentInfo finger;
    finger.name = "arm_right/finger_left";
    finger.type = "joint";
    finger.command_interfaces = {interface("position")};
    finger.state_interfaces = {interface("position"), interface("velocity"), interface("effort")};
    info.joints.push_back(finger);
  }
  return info;
}

class RebotArmRSHardwareTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    hardware_ = loader_.createSharedInstance("rebotarm_hardware/RebotArmRSHardware");
    ASSERT_NE(hardware_, nullptr);
  }

  pluginlib::ClassLoader<hardware_interface::SystemInterface> loader_{
    "hardware_interface", "hardware_interface::SystemInterface"};
  std::shared_ptr<hardware_interface::SystemInterface> hardware_;
};

TEST_F(RebotArmRSHardwareTest, ExportsArmAndGripperInterfaces)
{
  ASSERT_EQ(hardware_->on_init(make_info(true)), CallbackReturn::SUCCESS);
  EXPECT_EQ(hardware_->export_state_interfaces().size(), 7u * 3u);
  EXPECT_EQ(hardware_->export_command_interfaces().size(), 6u * 3u + 1u);
}

TEST_F(RebotArmRSHardwareTest, ArmWithoutGripper)
{
  ASSERT_EQ(hardware_->on_init(make_info(false)), CallbackReturn::SUCCESS);
  EXPECT_EQ(hardware_->export_state_interfaces().size(), 6u * 3u);
  EXPECT_EQ(hardware_->export_command_interfaces().size(), 6u * 3u);
}

TEST_F(RebotArmRSHardwareTest, AcceptsHexAndDecimalIdsAndGains)
{
  auto info = make_info(true);
  info.hardware_parameters["motor_ids"] = "1 2 3 0x04 0x05 0x06";
  info.hardware_parameters["motor_models"] = "rs-06,rs-06,rs-06,rs-00,rs-00,rs-00";
  info.hardware_parameters["host_id"] = "253";
  info.hardware_parameters["kp1"] = "100.0";
  info.hardware_parameters["kd6"] = "1.5";
  info.hardware_parameters["baud"] = "921600";
  EXPECT_EQ(hardware_->on_init(info), CallbackReturn::SUCCESS);
}

TEST_F(RebotArmRSHardwareTest, RejectsWrongJointCount)
{
  auto info = make_info(false);
  info.joints.pop_back();
  EXPECT_EQ(hardware_->on_init(info), CallbackReturn::ERROR);
}

TEST_F(RebotArmRSHardwareTest, RejectsUnknownInterface)
{
  auto info = make_info(false);
  info.joints[0].command_interfaces.push_back(interface("acceleration"));
  EXPECT_EQ(hardware_->on_init(info), CallbackReturn::ERROR);
}

TEST_F(RebotArmRSHardwareTest, RejectsMalformedParameters)
{
  for (const auto & [key, value] : std::vector<std::pair<std::string, std::string>>{
      {"kp1", "stiff"}, {"kd2", "-1"}, {"motor_ids", "1 2 3"}, {"baud", "fast"},
      {"gripper_travel", "0"}, {"motor_models", "rs-06 rs-06 rs-06 rs-00 rs-00 4310"},
      {"motor_ids", "1 2 3 4 5 5"}, {"gripper_motor_id", "0x06"}, {"host_id", "0x100"},
      {"motor_ids", "0 2 3 4 5 6"}})
  {
    auto info = make_info(true);
    info.hardware_parameters[key] = value;
    EXPECT_EQ(hardware_->on_init(info), CallbackReturn::ERROR) << key << "=" << value;
  }
}

}  // namespace
