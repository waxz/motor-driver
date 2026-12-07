// CAN adapter: SocketCAN (Linux), the kernel's CAN API. Any interface the kernel knows as a CAN device. The Jetson Orin NX's CAN
// (mttcan) and USB-CAN adapters with a kernel driver (gs_usb / candleLight, PEAK, Kvaser, ...)
// appear as can0, can1, ... Bring the interface up first, e.g.
//   sudo ip link set can0 up type can bitrate 1000000 restart-ms 100
//   {"bus": "socketcan", "interface": "can0"}
// Classic CAN frames (8 bytes); error frames are decoded into state() (bus-off, error-passive, ...).
// Built as the plugin motorlab_can_socketcan (can_bus_plugin.h) on Linux.

#ifdef __linux__

#include "drivers/can/adapters/export_can_bus.h"

#include <linux/can.h>
#include <linux/can/error.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstring>
#include <iostream>

namespace motorlab {

namespace {

double monotonic() {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

class SocketCanBus : public CanBus {
public:
  SocketCanBus(int fd, std::string ifname) : fd_(fd), ifname_(std::move(ifname)) { state_.health = CanBusState::Active; }
  ~SocketCanBus() override { ::close(fd_); }

  bool send(const CanFrame& f) override {
    can_frame raw{};
    raw.can_id = f.extended ? (f.id & CAN_EFF_MASK) | CAN_EFF_FLAG : (f.id & CAN_SFF_MASK);
    raw.can_dlc = f.len > 8 ? 8 : f.len;
    std::memcpy(raw.data, f.data.data(), raw.can_dlc);
    const ssize_t n = ::write(fd_, &raw, sizeof(raw));
    if (n != static_cast<ssize_t>(sizeof(raw))) {
      ++state_.send_failures;
      state_.last_error = std::string("send: ") + std::strerror(errno) +
                          (errno == ENOBUFS ? " (tx queue full: nothing acknowledges the frames? check wiring, bitrate, termination)"
                                            : "");
      if (!warned_) std::cerr << "socketcan " << ifname_ << ": " << state_.last_error << '\n';
      warned_ = true;
      return false;
    }
    ++state_.sent;
    return true;
  }

  bool receive(CanFrame& f, double timeout) override {
    const double deadline = monotonic() + std::max(0.0, timeout);
    while (true) {
      const double left = deadline - monotonic();
      pollfd p{fd_, POLLIN, 0};
      const int ms = left <= 0 ? 0 : static_cast<int>(std::ceil(left * 1000.0));
      if (::poll(&p, 1, ms) <= 0) return false;
      can_frame raw{};
      if (::read(fd_, &raw, sizeof(raw)) != static_cast<ssize_t>(sizeof(raw))) return false;
      if (raw.can_id & CAN_ERR_FLAG) {  // an error frame: into the state, then keep waiting for data
        onError(raw);
        continue;
      }
      ++state_.received;
      if (state_.health == CanBusState::BusOff) state_.health = CanBusState::Active;  // traffic again: recovered
      f.extended = (raw.can_id & CAN_EFF_FLAG) != 0;
      f.id = raw.can_id & (f.extended ? CAN_EFF_MASK : CAN_SFF_MASK);
      f.len = raw.can_dlc;
      std::memcpy(f.data.data(), raw.data, 8);
      f.time = monotonic();
      return true;
    }
  }

  std::string name() const override { return "socketcan " + ifname_; }
  CanBusState state() const override { return state_; }

private:
  void onError(const can_frame& e) {
    ++state_.error_frames;
    const canid_t c = e.can_id;
    if (c & CAN_ERR_BUSOFF) {
      state_.health = CanBusState::BusOff;
      state_.last_error = "bus-off (the controller stopped; `ip link set ... restart-ms 100` restarts it)";
    } else if (c & CAN_ERR_CRTL) {
      const uint8_t d = e.data[1];
      if (d & (CAN_ERR_CRTL_RX_PASSIVE | CAN_ERR_CRTL_TX_PASSIVE)) state_.health = CanBusState::Passive;
      else if (d & (CAN_ERR_CRTL_RX_WARNING | CAN_ERR_CRTL_TX_WARNING)) state_.health = CanBusState::Warning;
#ifdef CAN_ERR_CRTL_ACTIVE
      else if (d & CAN_ERR_CRTL_ACTIVE) state_.health = CanBusState::Active;
#endif
      if (d & (CAN_ERR_CRTL_RX_OVERFLOW | CAN_ERR_CRTL_TX_OVERFLOW)) state_.last_error = "controller buffer overflow";
      else state_.last_error = state_.health == CanBusState::Passive ? "controller error-passive"
                             : state_.health == CanBusState::Warning ? "controller error-warning" : "controller error-active";
    } else if (c & CAN_ERR_ACK) {
      state_.last_error = "no acknowledge (no other node on the bus, or a wrong bitrate)";
    } else if (c & CAN_ERR_PROT) {
      state_.last_error = "protocol error (bit / form / stuff error: bitrate, termination, wiring)";
    } else if (c & CAN_ERR_TX_TIMEOUT) {
      state_.last_error = "transmit timeout";
    } else if (c & CAN_ERR_RESTARTED) {
      state_.health = CanBusState::Active;
      state_.last_error = "controller restarted";
    } else {
      state_.last_error = "error frame";
    }
  }

  int fd_;
  std::string ifname_;
  bool warned_ = false;
  CanBusState state_;
};

}  // namespace

std::unique_ptr<CanBus> openSocketCan(const nlohmann::json& config) {
  const std::string ifname = config.value("interface", "can0");
  const int fd = ::socket(PF_CAN, SOCK_RAW, CAN_RAW);
  if (fd < 0) {
    std::cerr << "socketcan: cannot create a CAN socket: " << std::strerror(errno) << '\n';
    return nullptr;
  }
  ifreq ifr{};
  std::strncpy(ifr.ifr_name, ifname.c_str(), IFNAMSIZ - 1);
  if (::ioctl(fd, SIOCGIFINDEX, &ifr) < 0) {
    std::cerr << "socketcan: no interface " << ifname << " (" << std::strerror(errno)
              << "); bring it up: sudo ip link set " << ifname << " up type can bitrate 1000000\n";
    ::close(fd);
    return nullptr;
  }
  // Error frames too: bus-off, error-passive, missing acknowledge, protocol errors
  const can_err_mask_t errors = CAN_ERR_TX_TIMEOUT | CAN_ERR_CRTL | CAN_ERR_PROT | CAN_ERR_ACK | CAN_ERR_BUSOFF |
                                CAN_ERR_BUSERROR | CAN_ERR_RESTARTED;
  ::setsockopt(fd, SOL_CAN_RAW, CAN_RAW_ERR_FILTER, &errors, sizeof(errors));
  sockaddr_can addr{};
  addr.can_family = AF_CAN;
  addr.can_ifindex = ifr.ifr_ifindex;
  if (::bind(fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
    std::cerr << "socketcan: cannot bind " << ifname << ": " << std::strerror(errno) << '\n';
    ::close(fd);
    return nullptr;
  }
  return std::make_unique<SocketCanBus>(fd, ifname);
}

}  // namespace motorlab

MOTORLAB_CAN_EXPORT_BUS(motorlab::openSocketCan)

#endif  // __linux__
