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

#include "rebot_hardware/socketcan_transport.hpp"

#include <fcntl.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>

namespace rebot_hardware
{

SocketCanTransport::~SocketCanTransport() {close();}

struct can_frame SocketCanTransport::to_linux_frame(const damiao::CanFrame & frame)
{
  struct can_frame cf{};
  cf.can_id = frame.id & CAN_SFF_MASK;
  cf.can_dlc = 8;
  std::memcpy(cf.data, frame.data.data(), 8);
  return cf;
}

bool SocketCanTransport::from_linux_frame(const struct can_frame & in, damiao::CanFrame & out)
{
  // Damiao motors exclusively use classic standard 11-bit data frames with DLC=8.
  if ((in.can_id & (CAN_ERR_FLAG | CAN_RTR_FLAG | CAN_EFF_FLAG)) != 0 || in.can_dlc != 8) {
    return false;
  }
  out.id = in.can_id & CAN_SFF_MASK;
  std::memcpy(out.data.data(), in.data, 8);
  return true;
}

bool SocketCanTransport::open(
  const std::string & interface_name, int /*baud_rate*/, std::string & error)
{
  close();

  if (interface_name.empty() || interface_name.size() >= IFNAMSIZ) {
    error = "invalid SocketCAN interface name '" + interface_name + "'";
    return false;
  }

  const int fd = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);
  if (fd < 0) {
    error = "socket(PF_CAN) failed: " + std::string(std::strerror(errno));
    return false;
  }

  struct ifreq ifr{};
  std::strncpy(ifr.ifr_name, interface_name.c_str(), IFNAMSIZ - 1);
  if (::ioctl(fd, SIOCGIFINDEX, &ifr) < 0) {
    error = "SocketCAN interface '" + interface_name + "' not found: " +
      std::string(std::strerror(errno));
    ::close(fd);
    return false;
  }
  const int ifindex = ifr.ifr_ifindex;

  if (::ioctl(fd, SIOCGIFFLAGS, &ifr) == 0 && (ifr.ifr_flags & IFF_UP) == 0) {
    error = "SocketCAN interface '" + interface_name +
      "' is DOWN. Bring it up first: sudo ip link set " + interface_name +
      " up type can bitrate 1000000";
    ::close(fd);
    return false;
  }

  const int flags = ::fcntl(fd, F_GETFL, 0);
  if (flags < 0 || ::fcntl(fd, F_SETFL, flags | O_NONBLOCK) < 0) {
    error = "failed to set O_NONBLOCK on '" + interface_name + "': " +
      std::string(std::strerror(errno));
    ::close(fd);
    return false;
  }

  struct sockaddr_can addr{};
  addr.can_family = AF_CAN;
  addr.can_ifindex = ifindex;
  if (::bind(fd, reinterpret_cast<struct sockaddr *>(&addr), sizeof(addr)) < 0) {
    error = "bind('" + interface_name + "') failed: " + std::string(std::strerror(errno));
    ::close(fd);
    return false;
  }

  std::lock_guard<std::mutex> lock(mutex_);
  fd_ = fd;
  return true;
}

void SocketCanTransport::close()
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
}

bool SocketCanTransport::send(const damiao::CanFrame & frame)
{
  const struct can_frame cf = to_linux_frame(frame);

  std::lock_guard<std::mutex> lock(mutex_);
  if (fd_ < 0) {return false;}

  int spins = 0;
  while (true) {
    const ssize_t n = ::write(fd_, &cf, sizeof(cf));
    if (n == static_cast<ssize_t>(sizeof(cf))) {
      return true;
    }
    if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == ENOBUFS)) {
      // Bounded retry keeps write() real-time safe under transient TX queue pressure.
      if (++spins > 100) {return false;}
      continue;
    }
    if (n < 0 && errno == EINTR) {
      continue;
    }
    return false;
  }
}

size_t SocketCanTransport::receive(damiao::CanFrame * out, size_t max_frames)
{
  std::lock_guard<std::mutex> lock(mutex_);
  if (fd_ < 0) {return 0;}

  size_t produced = 0;
  while (produced < max_frames) {
    struct can_frame cf{};
    const ssize_t n = ::read(fd_, &cf, sizeof(cf));
    if (n == static_cast<ssize_t>(sizeof(cf))) {
      damiao::CanFrame parsed;
      if (from_linux_frame(cf, parsed)) {
        out[produced++] = parsed;
      }
    } else if (n < 0 && errno == EINTR) {
      continue;
    } else {
      break;  // EAGAIN (no more frames) or error
    }
  }
  return produced;
}

size_t SocketCanTransport::receive_for(damiao::CanFrame * out, size_t max_frames, int timeout_ms)
{
  const size_t immediate = receive(out, max_frames);
  if (immediate > 0) {return immediate;}

  pollfd pfd{};
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (fd_ < 0) {return 0;}
    pfd.fd = fd_;
  }
  pfd.events = POLLIN;
  if (::poll(&pfd, 1, timeout_ms) <= 0) {return 0;}
  return receive(out, max_frames);
}

}  // namespace rebot_hardware
