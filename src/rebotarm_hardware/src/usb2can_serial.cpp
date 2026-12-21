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

#include "rebotarm_hardware/usb2can_serial.hpp"

#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>

namespace rebotarm_hardware
{

namespace
{

constexpr uint8_t kTxCmdForward = 0x03;
constexpr uint8_t kRxCmdFrame = 0x11;
constexpr int kWriteTimeoutMs = 5;

bool baud_constant(uint32_t baud, speed_t & speed)
{
  switch (baud) {
    case 115200: speed = B115200; return true;
    case 230400: speed = B230400; return true;
    case 460800: speed = B460800; return true;
    case 921600: speed = B921600; return true;
    case 1000000: speed = B1000000; return true;
    case 2000000: speed = B2000000; return true;
    default: return false;
  }
}

void put_u32_le(uint8_t * out, uint32_t value)
{
  for (int i = 0; i < 4; ++i) {
    out[i] = static_cast<uint8_t>(value >> (8 * i));
  }
}

}  // namespace

Usb2CanSerial::~Usb2CanSerial()
{
  close();
}

bool Usb2CanSerial::open(const std::string & port, uint32_t baud, std::string & error)
{
  close();
  speed_t speed{};
  if (!baud_constant(baud, speed)) {
    error = "unsupported baud " + std::to_string(baud);
    return false;
  }
  fd_ = ::open(port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
  if (fd_ < 0) {
    error = std::strerror(errno);
    return false;
  }
  termios tty{};
  if (tcgetattr(fd_, &tty) != 0) {
    error = std::string("tcgetattr: ") + std::strerror(errno);
    close();
    return false;
  }
  cfmakeraw(&tty);
  tty.c_cflag |= CLOCAL | CREAD;
  tty.c_cc[VMIN] = 0;
  tty.c_cc[VTIME] = 0;
  cfsetispeed(&tty, speed);
  cfsetospeed(&tty, speed);
  if (tcsetattr(fd_, TCSANOW, &tty) != 0) {
    error = std::string("tcsetattr: ") + std::strerror(errno);
    close();
    return false;
  }
  tcflush(fd_, TCIOFLUSH);
  rx_buffer_.clear();
  return true;
}

void Usb2CanSerial::close()
{
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
  rx_buffer_.clear();
}

std::array<uint8_t, Usb2CanSerial::kTxFrameSize> Usb2CanSerial::encode(const CanFrame & frame)
{
  std::array<uint8_t, kTxFrameSize> out{};
  out[0] = 0x55;
  out[1] = 0xAA;
  out[2] = static_cast<uint8_t>(kTxFrameSize);
  out[3] = kTxCmdForward;
  put_u32_le(&out[4], 1);  // send count
  put_u32_le(&out[8], 10);  // send interval
  out[12] = frame.extended ? 1 : 0;
  put_u32_le(&out[13], frame.id);
  out[17] = 0;  // data frame
  out[18] = frame.dlc > 8 ? 8 : frame.dlc;
  std::memcpy(&out[21], frame.data.data(), out[18]);
  return out;
}

void Usb2CanSerial::decode(std::vector<uint8_t> & buffer, std::vector<CanFrame> & out)
{
  size_t start = 0;
  while (buffer.size() - start >= kRxFrameSize) {
    const uint8_t * raw = &buffer[start];
    if (raw[0] != 0xAA || raw[kRxFrameSize - 1] != 0x55) {
      ++start;
      continue;
    }
    if (raw[1] == kRxCmdFrame) {
      CanFrame frame;
      frame.dlc = raw[2] & 0x3F;
      if (frame.dlc > 8) {
        frame.dlc = 8;
      }
      frame.extended = (raw[2] & 0x40) != 0;
      frame.id = static_cast<uint32_t>(raw[3]) | (static_cast<uint32_t>(raw[4]) << 8) |
        (static_cast<uint32_t>(raw[5]) << 16) | (static_cast<uint32_t>(raw[6]) << 24);
      std::memcpy(frame.data.data(), &raw[7], 8);
      out.push_back(frame);
    }
    start += kRxFrameSize;
  }
  buffer.erase(buffer.begin(), buffer.begin() + static_cast<std::ptrdiff_t>(start));
}

bool Usb2CanSerial::send(const CanFrame & frame)
{
  if (fd_ < 0) {
    return false;
  }
  const auto bytes = encode(frame);
  size_t written = 0;
  while (written < bytes.size()) {
    const ssize_t n = ::write(fd_, bytes.data() + written, bytes.size() - written);
    if (n > 0) {
      written += static_cast<size_t>(n);
      continue;
    }
    if (n < 0 && errno != EAGAIN && errno != EWOULDBLOCK && errno != EINTR) {
      return false;
    }
    pollfd pfd{fd_, POLLOUT, 0};
    if (::poll(&pfd, 1, kWriteTimeoutMs) <= 0) {
      return false;
    }
  }
  return true;
}

bool Usb2CanSerial::receive(std::vector<CanFrame> & out)
{
  if (fd_ < 0) {
    return false;
  }
  uint8_t chunk[1024];
  while (true) {
    const ssize_t n = ::read(fd_, chunk, sizeof(chunk));
    if (n > 0) {
      rx_buffer_.insert(rx_buffer_.end(), chunk, chunk + n);
      continue;
    }
    if (n == 0 || errno == EAGAIN || errno == EWOULDBLOCK) {
      break;
    }
    if (errno != EINTR) {
      return false;
    }
  }
  decode(rx_buffer_, out);
  return true;
}

}  // namespace rebotarm_hardware
