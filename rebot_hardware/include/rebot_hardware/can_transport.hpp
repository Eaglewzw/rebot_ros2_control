// Copyright 2026 reBot ros2_control contributors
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

#ifndef REBOT_HARDWARE__CAN_TRANSPORT_HPP_
#define REBOT_HARDWARE__CAN_TRANSPORT_HPP_

/// \file can_transport.hpp
/// \brief Abstract CAN transport interface for Damiao motor buses.
///
/// Decouples ReBotSystemHardware from the physical bus backend so that
/// Damiao USB-CAN serial bridges (/dev/ttyACM*) and native Linux SocketCAN
/// (can0) or mock unit-test transports can share the exact same hardware
/// plugin logic.

#include <cstddef>
#include <string>

#include "rebot_hardware/damiao_motor_driver.hpp"

namespace rebot_hardware
{

class CanTransport
{
public:
  virtual ~CanTransport() = default;

  /// Open the transport endpoint (e.g., serial device or SocketCAN interface).
  virtual bool open(const std::string & endpoint, int baud_rate, std::string & error) = 0;

  /// Close the transport endpoint (idempotent).
  virtual void close() = 0;

  /// Return true when the transport is open and ready for I/O.
  virtual bool is_open() const = 0;

  /// Non-blocking transmit of one classic CAN frame.
  virtual bool send(const damiao::CanFrame & frame) = 0;

  /// Non-blocking receive of available CAN frames (up to `max_frames`).
  virtual size_t receive(damiao::CanFrame * out, size_t max_frames) = 0;

  /// Blocking receive with timeout, for non-realtime lifecycle transitions.
  virtual size_t receive_for(damiao::CanFrame * out, size_t max_frames, int timeout_ms) = 0;
};

}  // namespace rebot_hardware

#endif  // REBOT_HARDWARE__CAN_TRANSPORT_HPP_
