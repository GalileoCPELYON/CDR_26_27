// Copyright 2026 Équipe Galileo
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

#include "datagram_bus.hpp"

#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>

#include <cerrno>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <stdexcept>
#include <string>

namespace galileo_sim_motors
{

namespace
{

// struct can_frame of SocketCAN: identifier, length, three padding bytes, data.
constexpr std::size_t kFrameSize = 16;
constexpr std::size_t kLengthOffset = 4;
constexpr std::size_t kDataOffset = 8;
constexpr uint32_t kStandardMask = 0x7FF;
// Extended, remote and error flags: never a catalogue frame.
constexpr uint32_t kSpecial = 0xE0000000u;

// An abstract address: a leading zero byte, then the name, not terminated.
socklen_t address(const std::string & name, sockaddr_un & out)
{
  std::memset(&out, 0, sizeof out);
  out.sun_family = AF_UNIX;
  if (name.size() + 1 > sizeof out.sun_path) {
    throw std::runtime_error("bus name too long: " + name);
  }
  std::memcpy(out.sun_path + 1, name.data(), name.size());
  return static_cast<socklen_t>(offsetof(sockaddr_un, sun_path) + 1 + name.size());
}

}  // namespace

DatagramBus::DatagramBus(const std::string & name)
: peer_(name + ".pi")
{
  fd_ = socket(AF_UNIX, SOCK_DGRAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
  if (fd_ < 0) {
    throw std::runtime_error(std::string("socket: ") + std::strerror(errno));
  }
  sockaddr_un own{};
  const socklen_t length = address(name + ".board", own);
  if (bind(fd_, reinterpret_cast<const sockaddr *>(&own), length) < 0) {
    const std::string why = std::strerror(errno);
    close(fd_);
    throw std::runtime_error("bind " + name + ".board: " + why);
  }
}

DatagramBus::~DatagramBus()
{
  close(fd_);
}

bool DatagramBus::receive(can_frame_t & frame)
{
  uint8_t buffer[kFrameSize];
  while (true) {
    const ssize_t n = recv(fd_, buffer, sizeof buffer, 0);
    if (n < 0) {
      return false;
    }
    if (n != static_cast<ssize_t>(kFrameSize)) {
      continue;
    }
    uint32_t id = 0;
    std::memcpy(&id, buffer, sizeof id);
    const uint8_t length = buffer[kLengthOffset];
    if ((id & kSpecial) != 0 || length > CAN_MAX_DLC) {
      continue;
    }
    frame.id = id & kStandardMask;
    frame.len = length;
    std::memcpy(frame.data, buffer + kDataOffset, length);
    return true;
  }
}

int DatagramBus::send(const can_frame_t & frame)
{
  uint8_t buffer[kFrameSize] = {};
  const uint32_t id = frame.id & kStandardMask;
  std::memcpy(buffer, &id, sizeof id);
  buffer[kLengthOffset] = frame.len;
  std::memcpy(buffer + kDataOffset, frame.data, frame.len);
  sockaddr_un peer{};
  const socklen_t length = address(peer_, peer);
  if (sendto(fd_, buffer, sizeof buffer, 0, reinterpret_cast<const sockaddr *>(&peer), length) ==
    static_cast<ssize_t>(sizeof buffer))
  {
    return 0;
  }
  // Nobody bound at the other end yet, or any more: the frame is lost.
  return errno == ECONNREFUSED || errno == ENOENT ? 0 : -1;
}

}  // namespace galileo_sim_motors
