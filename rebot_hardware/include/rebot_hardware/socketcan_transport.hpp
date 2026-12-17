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

#ifndef REBOT_HARDWARE__SOCKETCAN_TRANSPORT_HPP_
#define REBOT_HARDWARE__SOCKETCAN_TRANSPORT_HPP_

/// \file socketcan_transport.hpp
/// \brief Native Linux SocketCAN (PF_CAN / CAN_RAW) transport for Damiao motors.
///
/// Works with any Linux SocketCAN adapter (PEAK PCAN-USB, gs_usb / CANable,
/// Kvaser, slcan, vcan0, etc.). Configure bitrate at the OS level before
/// launching, e.g.:
///   sudo ip link set can0 up type can bitrate 1000000

#include <linux/can.h>

#include <cstddef>
#include <mutex>
#include <string>

#include "rebot_hardware/can_transport.hpp"

namespace rebot_hardware
{

/// Thread-safe, non-blocking Linux SocketCAN transport implementing CanTransport.
class SocketCanTransport : public CanTransport
{
public:
  SocketCanTransport() = default;
  ~SocketCanTransport() override;
  SocketCanTransport(const SocketCanTransport &) = delete;
  SocketCanTransport & operator=(const SocketCanTransport &) = delete;

  /// Convert between damiao::CanFrame and Linux struct can_frame (standard 11-bit, DLC=8).
  static struct can_frame to_linux_frame(const damiao::CanFrame & frame);
  static bool from_linux_frame(const struct can_frame & in, damiao::CanFrame & out);

  /// Open and bind a non-blocking CAN_RAW socket on `interface_name` (e.g. "can0").
  /// `baud_rate` is unused because SocketCAN bitrate is configured via netlink / ip link.
  bool open(const std::string & interface_name, int baud_rate, std::string & error) override;
  void close() override;
  bool is_open() const override {return fd_ >= 0;}

  /// Non-blocking send of one standard 8-byte CAN frame.
  bool send(const damiao::CanFrame & frame) override;

  /// Drain available standard 8-byte CAN frames into `out` (up to `max_frames`).
  size_t receive(damiao::CanFrame * out, size_t max_frames) override;

  /// Blocking receive with timeout, for non-realtime lifecycle transitions.
  size_t receive_for(damiao::CanFrame * out, size_t max_frames, int timeout_ms) override;

private:
  int fd_{-1};
  std::mutex mutex_;
};

}  // namespace rebot_hardware

#endif  // REBOT_HARDWARE__SOCKETCAN_TRANSPORT_HPP_
