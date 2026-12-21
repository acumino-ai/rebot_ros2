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

// The RS plugin against simulated motors behind a pseudo terminal

#include <fcntl.h>
#include <gtest/gtest.h>
#include <poll.h>
#include <stdlib.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/system_interface.hpp"
#include "pluginlib/class_loader.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"

namespace
{

using hardware_interface::CallbackReturn;
using hardware_interface::return_type;
using std::chrono::milliseconds;

constexpr size_t kMotors = 7;

/// Seven motors that answer every command
class FakeArm
{
public:
  struct Motor
  {
    uint16_t position{0x7FFF};  // raw, 0x7FFF = 0 rad
    bool enabled{false};
    int disables{0};
    int commands{0};            // MIT commands
    uint16_t last_target{0};
    uint16_t last_kp{0};
    uint16_t last_kd{0};
    bool blocked{false};
    double load{0.0};           // [Nm] at 0 rad
    double load_slope{0.0};     // [Nm/rad]
    int largest_step{0};        // between consecutive targets with a position gain
    double last_torque{0.0};    // raw, 0x7FFF = 0 Nm
  };

  FakeArm()
  {
    master_ = posix_openpt(O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (master_ < 0 || grantpt(master_) != 0 || unlockpt(master_) != 0) {
      return;
    }
    port_ = ptsname(master_);
    // Keeps the master readable while the plugin has the port closed
    slave_ = ::open(port_.c_str(), O_RDWR | O_NOCTTY);
    termios tio{};
    tcgetattr(slave_, &tio);
    cfmakeraw(&tio);
    tcsetattr(slave_, TCSANOW, &tio);
    // The closed gripper reads one turn low, -6.279 rad
    motors_[1].position = 0x7FFF - 80;
    motors_[6].position = 16394;
    thread_ = std::thread([this] {run();});
  }

  ~FakeArm()
  {
    stop_ = true;
    if (thread_.joinable()) {thread_.join();}
    if (slave_ >= 0) {::close(slave_);}
    if (master_ >= 0) {::close(master_);}
  }

  const std::string & port() const {return port_;}

  void place(size_t motor, double radians, bool blocked = false)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    motors_[motor].position = static_cast<uint16_t>((radians / kPositionMax + 1.0) * 0x7FFF);
    motors_[motor].blocked = blocked;
  }

  void load(size_t motor, double at_zero, double slope)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    motors_[motor].load = at_zero;
    motors_[motor].load_slope = slope;
  }

  static double radians(uint16_t raw) {return (raw / 32767.0 - 1.0) * kPositionMax;}

  std::array<Motor, kMotors> motors()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return motors_;
  }

private:
  static constexpr double kPositionMax = 12.566370614359172;

  void run()
  {
    std::vector<uint8_t> buffer;
    while (!stop_) {
      pollfd fd{master_, POLLIN, 0};
      ::poll(&fd, 1, 5);
      uint8_t chunk[512];
      const ssize_t n = ::read(master_, chunk, sizeof(chunk));
      if (n > 0) {buffer.insert(buffer.end(), chunk, chunk + n);}
      while (buffer.size() >= 30) {
        handle(buffer.data());
        buffer.erase(buffer.begin(), buffer.begin() + 30);
      }
    }
  }

  void handle(const uint8_t * frame)
  {
    const uint32_t id = frame[13] | frame[14] << 8 | frame[15] << 16 |
      static_cast<uint32_t>(frame[16]) << 24;
    const uint8_t * data = frame + 21;
    const uint8_t motor_id = id & 0xFF;
    const uint8_t type = id >> 24;
    if (motor_id < 1 || motor_id > kMotors) {return;}

    std::lock_guard<std::mutex> lock(mutex_);
    Motor & motor = motors_[motor_id - 1];
    if (type == 17) {  // parameter read: every parameter is 0, so run_mode = MIT
      reply(17u << 24 | motor_id << 8 | 0xFD, {data[0], data[1], 0, 0, 0, 0, 0, 0});
      return;
    }
    if (type == 3) {
      motor.enabled = true;
    } else if (type == 4) {
      motor.enabled = false;
      ++motor.disables;
    } else if (type == 1) {
      ++motor.commands;
      const uint16_t target = data[0] << 8 | data[1];
      if ((data[4] || data[5]) && motor.enabled) {
        motor.largest_step = std::max(motor.largest_step, std::abs(target - motor.position));
        if (!motor.blocked) {
          // At rest under the load, as an rs-06: kp (target - position) + torque = load
          const double kp = (data[4] << 8 | data[5]) / 65535.0 * 5000.0;
          const double torque = ((id >> 8 & 0xFFFF) / 32767.0 - 1.0) * 36.0;
          const double load = motor.load + motor.load_slope * radians(motor.position);
          const double sag = motor.load != 0.0 ? (load - torque) / kp : 0.0;
          motor.position = target - static_cast<int>(sag / kPositionMax * 0x7FFF);
        }
      }
      motor.last_target = target;
      motor.last_torque = id >> 8 & 0xFFFF;
      motor.last_kp = data[4] << 8 | data[5];
      motor.last_kd = data[6] << 8 | data[7];
    }
    const uint32_t mode = motor.enabled ? 2 : 0;
    reply(
      2u << 24 | mode << 22 | motor_id << 8 | 0xFD,
      {static_cast<uint8_t>(motor.position >> 8), static_cast<uint8_t>(motor.position & 0xFF),
        0x7F, 0xFF, 0x7F, 0xFF, 0x01, 0x04});
  }

  void reply(uint32_t id, const std::array<uint8_t, 8> & data)
  {
    std::array<uint8_t, 16> frame{0xAA, 0x11, 8 | 1 << 6};
    for (int i = 0; i < 4; ++i) {frame[3 + i] = id >> (8 * i) & 0xFF;}
    std::copy(data.begin(), data.end(), frame.begin() + 7);
    frame[15] = 0x55;
    EXPECT_EQ(::write(master_, frame.data(), frame.size()), 16);
  }

  int master_{-1};
  int slave_{-1};
  std::string port_;
  std::mutex mutex_;
  std::array<Motor, kMotors> motors_{};
  std::atomic<bool> stop_{false};
  std::thread thread_;
};

hardware_interface::HardwareInfo make_info(const std::string & port, bool home)
{
  hardware_interface::HardwareInfo info;
  info.name = "RebotArmRS";
  info.type = "system";
  info.hardware_parameters["serial_port"] = port;
  info.hardware_parameters["home_on_deactivate"] = home ? "true" : "false";
  for (size_t i = 1; i <= kMotors; ++i) {
    hardware_interface::ComponentInfo joint;
    joint.name = i < kMotors ? "joint" + std::to_string(i) : "finger_left";
    joint.type = "joint";
    for (const char * name : {"position", "velocity", "effort"}) {
      hardware_interface::InterfaceInfo interface;
      interface.name = name;
      joint.state_interfaces.push_back(interface);
      if (i < kMotors || interface.name == "position") {
        joint.command_interfaces.push_back(interface);
      }
    }
    info.joints.push_back(joint);
  }
  return info;
}

class RebotArmRSLifecycleTest : public ::testing::Test
{
protected:
  void SetUp() override {start(false);}

  void start(bool home)
  {
    ASSERT_FALSE(arm_.port().empty());
    hardware_ = loader_.createSharedInstance("rebotarm_hardware/RebotArmRSHardware");
    ASSERT_EQ(hardware_->on_init(make_info(arm_.port(), home)), CallbackReturn::SUCCESS);
    ASSERT_EQ(hardware_->on_configure(state_), CallbackReturn::SUCCESS);
  }

  void spin(int cycles)
  {
    for (int i = 0; i < cycles; ++i) {
      ASSERT_EQ(hardware_->read(time_, period_), return_type::OK) << "cycle " << i;
      ASSERT_EQ(hardware_->write(time_, period_), return_type::OK) << "cycle " << i;
      std::this_thread::sleep_for(milliseconds(4));
    }
  }

  FakeArm arm_;
  pluginlib::ClassLoader<hardware_interface::SystemInterface> loader_{
    "hardware_interface", "hardware_interface::SystemInterface"};
  std::shared_ptr<hardware_interface::SystemInterface> hardware_;
  rclcpp_lifecycle::State state_;
  rclcpp::Time time_{0, 0, RCL_STEADY_TIME};
  rclcpp::Duration period_{0, 4000000};
};

TEST_F(RebotArmRSLifecycleTest, InactiveNeverEnablesTheMotors)
{
  spin(25);
  for (const auto & motor : arm_.motors()) {
    EXPECT_FALSE(motor.enabled);
    EXPECT_EQ(motor.commands, 0);
  }
}

TEST_F(RebotArmRSLifecycleTest, StaysEnabledWithoutJumpingAfterActivation)
{
  spin(5);
  ASSERT_EQ(hardware_->on_activate(state_), CallbackReturn::SUCCESS);
  const auto before = arm_.motors();
  spin(50);
  std::this_thread::sleep_for(milliseconds(50));
  const auto after = arm_.motors();
  for (size_t i = 0; i < kMotors; ++i) {
    EXPECT_TRUE(after[i].enabled) << "motor " << i + 1;
    EXPECT_EQ(after[i].disables, before[i].disables) << "motor " << i + 1;
    EXPECT_GE(after[i].commands - before[i].commands, 45) << "motor " << i + 1;
    // No jump on power-up
    EXPECT_NEAR(after[i].last_target, after[i].position, 2) << "motor " << i + 1;
  }
}

TEST_F(RebotArmRSLifecycleTest, FloatsUntilAMotionInterfaceIsClaimed)
{
  const auto expect_gains = [this](size_t i, double kp, double kd) {
      const bool rs06 = i < 3;
      const auto motor = arm_.motors()[i];
      EXPECT_NEAR(motor.last_kp / 65535.0 * (rs06 ? 5000.0 : 500.0), kp, 0.1) << "motor " << i + 1;
      EXPECT_NEAR(motor.last_kd / 65535.0 * (rs06 ? 100.0 : 5.0), kd, 0.01) << "motor " << i + 1;
    };
  const auto settle = [this] {
      spin(5);
      std::this_thread::sleep_for(milliseconds(50));
    };
  const std::vector<double> kp = {50, 150, 150, 50, 50, 50};
  const std::vector<double> kd = {3, 10, 10, 5, 4, 4};
  std::vector<std::string> effort, position, velocity;
  for (size_t i = 1; i < kMotors; ++i) {
    effort.push_back("joint" + std::to_string(i) + "/effort");
    position.push_back("joint" + std::to_string(i) + "/position");
    velocity.push_back("joint" + std::to_string(i) + "/velocity");
  }

  ASSERT_EQ(hardware_->on_activate(state_), CallbackReturn::SUCCESS);
  ASSERT_EQ(hardware_->perform_command_mode_switch(effort, {}), return_type::OK);
  settle();
  for (size_t i = 0; i < kMotors - 1; ++i) {expect_gains(i, 0.0, 1.0);}
  expect_gains(kMotors - 1, 50.0, 4.0);  // the gripper keeps holding

  ASSERT_EQ(hardware_->perform_command_mode_switch(position, {}), return_type::OK);
  settle();
  for (size_t i = 0; i < kMotors - 1; ++i) {expect_gains(i, kp[i], kd[i]);}

  ASSERT_EQ(hardware_->perform_command_mode_switch(velocity, position), return_type::OK);
  settle();
  for (size_t i = 0; i < kMotors - 1; ++i) {expect_gains(i, 0.0, kd[i]);}

  ASSERT_EQ(hardware_->perform_command_mode_switch({}, velocity), return_type::OK);
  settle();
  for (size_t i = 0; i < kMotors - 1; ++i) {expect_gains(i, 0.0, 1.0);}
}

TEST_F(RebotArmRSLifecycleTest, ActivatesAgainAfterDeactivation)
{
  for (int round = 0; round < 2; ++round) {
    ASSERT_EQ(hardware_->on_activate(state_), CallbackReturn::SUCCESS);
    spin(10);
    ASSERT_EQ(hardware_->on_deactivate(state_), CallbackReturn::SUCCESS);
    spin(10);
    for (const auto & motor : arm_.motors()) {
      EXPECT_FALSE(motor.enabled);
    }
  }
}

class RebotArmRSHomingTest : public RebotArmRSLifecycleTest
{
protected:
  void SetUp() override {}

  /// Activates with an effort on joint 3, deactivates, returns the seconds taken
  double deactivate(double effort = 7.0)
  {
    start(true);
    EXPECT_EQ(hardware_->on_activate(state_), CallbackReturn::SUCCESS);
    EXPECT_EQ(hardware_->perform_command_mode_switch({"joint3/effort"}, {}), return_type::OK);
    auto commands = hardware_->export_command_interfaces();
    for (auto & command : commands) {
      if (command.get_name() == "joint3/effort") {EXPECT_TRUE(command.set_value(effort));}
    }
    spin(5);
    const auto begin = std::chrono::steady_clock::now();
    EXPECT_EQ(hardware_->on_deactivate(state_), CallbackReturn::SUCCESS);
    const std::chrono::duration<double> taken = std::chrono::steady_clock::now() - begin;
    std::this_thread::sleep_for(milliseconds(50));
    return taken.count();
  }
};

TEST_F(RebotArmRSHomingTest, ReturnsHomeSmoothlyThenDisables)
{
  arm_.place(0, -0.3);
  arm_.place(1, 0.4);
  arm_.place(2, 0.5);
  const double taken = deactivate();
  EXPECT_NEAR(taken, 2.0 + 1.5, 0.5);  // homing, then fading out
  const auto motors = arm_.motors();
  for (size_t i = 0; i < kMotors; ++i) {
    EXPECT_FALSE(motors[i].enabled) << "motor " << i + 1;
  }
  for (size_t i = 0; i < kMotors - 1; ++i) {
    EXPECT_NEAR(FakeArm::radians(motors[i].position), 0.0, 0.002) << "motor " << i + 1;
    EXPECT_LT(motors[i].largest_step * 12.566 / 32767, 0.02) << "motor " << i + 1;
  }
  EXPECT_NEAR(motors[6].position, 16394, 3);
  EXPECT_NEAR(motors[2].last_torque, 0x7FFF, 100);
}

TEST_F(RebotArmRSHomingTest, FollowsTheChangingGravityLoad)
{
  // -7 Nm folded, +7 Nm at home: kp alone would sag past the blocked threshold
  arm_.place(2, 0.7);
  arm_.load(2, 7.0, -20.0);
  EXPECT_NEAR(deactivate(-7.0), 2.8 + 1.5, 0.5);
  EXPECT_NEAR(FakeArm::radians(arm_.motors()[2].position), 0.0, 0.01);
}

TEST_F(RebotArmRSHomingTest, LetsTheArmDownWhereItIsBlocked)
{
  arm_.place(1, 1.5, true);
  const double taken = deactivate();
  EXPECT_LT(taken, 4.0);
  const auto motors = arm_.motors();
  for (const auto & motor : motors) {EXPECT_FALSE(motor.enabled);}
  EXPECT_NEAR(FakeArm::radians(motors[1].position), 1.5, 0.001);
  EXPECT_LT(motors[1].largest_step * 12.566 / 32767, 0.11);
  EXPECT_EQ(motors[1].last_kp, 0);
}

}  // namespace
