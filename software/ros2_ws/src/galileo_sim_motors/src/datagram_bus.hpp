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

// The simulated robot bus (ADR-054): classic CAN frames as datagrams between
// two abstract Unix sockets named after the bus, "<bus>.board" for the motor
// board and "<bus>.pi" for galileo_hal_can (DatagramTransport). Each datagram
// is one struct can_frame of SocketCAN, 16 bytes. Like vcan, the bus has no
// arbitration and no acknowledgement: a frame nobody listens to is lost.
// Linux only, as the abstract namespace is.

#ifndef DATAGRAM_BUS_HPP_
#define DATAGRAM_BUS_HPP_

#include <string>

extern "C" {
#include "common/can_frame.h"
}

namespace galileo_sim_motors
{

class DatagramBus
{
public:
  // Binds the board's end of the bus; throws std::runtime_error if it cannot.
  explicit DatagramBus(const std::string & name);
  ~DatagramBus();
  DatagramBus(const DatagramBus &) = delete;
  DatagramBus & operator=(const DatagramBus &) = delete;

  // Non-blocking: false when no frame waits; malformed datagrams are skipped.
  bool receive(can_frame_t & frame);
  // Non-blocking: 0 when sent or lost for want of a listener, -1 when the
  // receiver's queue is full.
  int send(const can_frame_t & frame);

private:
  int fd_{-1};
  std::string peer_;
};

}  // namespace galileo_sim_motors

#endif  // DATAGRAM_BUS_HPP_
