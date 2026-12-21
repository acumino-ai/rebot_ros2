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

#include <array>
#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

namespace rebotarm_hardware
{

struct CanFrame
{
  uint32_t id{0};
  bool extended{false};
  uint8_t dlc{0};
  std::array<uint8_t, 8> data{};
};

/**
 * The Damiao USB2CAN board, a serial CDC device (/dev/ttyACM*).
 *
 * To the board, 30 bytes:
 *   55 AA 1E cmd | count u32 | interval u32 | id type | can id u32 | frame type | dlc |
 *   2 bytes | data[8] | 1 byte
 * From the board, 16 bytes; cmd 0x11 is a received frame:
 *   AA cmd flags (dlc | extended << 6 | remote << 7) | can id u32 | data[8] | 55
 */
class Usb2CanSerial
{
public:
  static constexpr size_t kTxFrameSize = 30;
  static constexpr size_t kRxFrameSize = 16;

  Usb2CanSerial() = default;
  ~Usb2CanSerial();
  Usb2CanSerial(const Usb2CanSerial &) = delete;
  Usb2CanSerial & operator=(const Usb2CanSerial &) = delete;

  bool open(const std::string & port, uint32_t baud, std::string & error);
  void close();
  bool is_open() const {return fd_ >= 0;}

  bool send(const CanFrame & frame);

  /// Appends the frames received so far to out, without blocking
  bool receive(std::vector<CanFrame> & out);

  static std::array<uint8_t, kTxFrameSize> encode(const CanFrame & frame);

  /// Moves complete CAN frames from buffer to out, skipping garbage and other reports
  static void decode(std::vector<uint8_t> & buffer, std::vector<CanFrame> & out);

private:
  int fd_{-1};
  std::vector<uint8_t> rx_buffer_;
};

}  // namespace rebotarm_hardware
