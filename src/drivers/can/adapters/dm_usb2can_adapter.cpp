// CAN adapter: the Damiao USB2CAN board, without its SDK (the dm_u2can adapter uses the SDK): a USB serial device (/dev/ttyACM0 on Linux) that carries CAN frames
// in its own framing (as the DM SDK, u2can/include/damiao.h, without the SDK):
//   to the adapter, 30 bytes:  55 AA | len 0x1E | cmd 0x03 (forward, no status reply) | send times (u32)
//                              | interval (u32) | id type (0 std) | can id (u32) | frame type (0 data)
//                              | dlc | 0 | 0 | data[8] | crc (unused)
//   from the adapter, 16 bytes: AA | cmd (0x11: a received frame) | dlc:6 ide:1 rtr:1 | can id (u32)
//                              | data[8] | 55
// Little endian, packed.   {"bus": "dm_usb2can", "port": "/dev/ttyACM0", "baud": 921600}
// Built as the plugin motorlab_can_dm_usb2can (can_bus_plugin.h) on Linux / macOS.

#ifndef _WIN32

#include "drivers/can/adapters/export_can_bus.h"

#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstring>
#include <deque>
#include <iostream>

namespace motorlab {

namespace {

double monotonic() {
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

speed_t baudConstant(int baud) {
  switch (baud) {
    case 115200: return B115200;
    case 460800: return B460800;
    case 921600: return B921600;
#ifdef B1000000
    case 1000000: return B1000000;
#endif
    default: return 0;
  }
}

void putU32(uint8_t* p, uint32_t v) {
  p[0] = v & 0xFF, p[1] = (v >> 8) & 0xFF, p[2] = (v >> 16) & 0xFF, p[3] = (v >> 24) & 0xFF;
}

uint32_t getU32(const uint8_t* p) {
  return uint32_t(p[0]) | (uint32_t(p[1]) << 8) | (uint32_t(p[2]) << 16) | (uint32_t(p[3]) << 24);
}

class DmUsb2CanBus : public CanBus {
public:
  DmUsb2CanBus(int fd, std::string port) : fd_(fd), port_(std::move(port)) {}
  ~DmUsb2CanBus() override { ::close(fd_); }

  bool send(const CanFrame& f) override {
    uint8_t out[30] = {0x55, 0xAA, 0x1E, 0x03};
    putU32(out + 4, 1);    // send once
    putU32(out + 8, 10);   // interval (unused for one)
    out[12] = f.extended ? 1 : 0;
    putU32(out + 13, f.id);
    out[17] = 0;           // data frame
    out[18] = f.len > 8 ? 8 : f.len;
    out[19] = 0, out[20] = 0;
    std::memcpy(out + 21, f.data.data(), 8);
    out[29] = 0;
    if (::write(fd_, out, sizeof(out)) != static_cast<ssize_t>(sizeof(out))) {
      ++state_.send_failures;
      state_.last_error = std::string("serial write: ") + std::strerror(errno) + " (adapter unplugged?)";
      return false;
    }
    ++state_.sent;
    return true;
  }

  bool receive(CanFrame& f, double timeout) override {
    const double deadline = monotonic() + std::max(0.0, timeout);
    while (true) {
      if (parse(f)) return true;
      const double left = deadline - monotonic();
      pollfd p{fd_, POLLIN, 0};
      if (::poll(&p, 1, left <= 0 ? 0 : static_cast<int>(std::ceil(left * 1000.0))) <= 0) return parse(f);
      uint8_t buf[512];
      const ssize_t n = ::read(fd_, buf, sizeof(buf));
      if (n <= 0) return parse(f);
      rx_.insert(rx_.end(), buf, buf + n);
    }
  }

  std::string name() const override { return "dm_usb2can " + port_; }
  // The adapter does not report the CAN controller's error state over the serial link: counters only
  CanBusState state() const override { return state_; }

private:
  // One received CAN frame out of the byte stream (resynchronizes on AA ... 55)
  bool parse(CanFrame& f) {
    while (rx_.size() >= 16) {
      if (rx_[0] != 0xAA || rx_[15] != 0x55) {
        rx_.pop_front();
        continue;
      }
      uint8_t frame[16];
      std::copy(rx_.begin(), rx_.begin() + 16, frame);
      rx_.erase(rx_.begin(), rx_.begin() + 16);
      if (frame[1] != 0x11) continue;  // status replies (send ok / fail, heartbeat): not CAN data
      f.len = frame[2] & 0x3F;
      f.extended = (frame[2] >> 6) & 1;
      f.id = getU32(frame + 3);
      std::memcpy(f.data.data(), frame + 7, 8);
      f.time = monotonic();
      ++state_.received;
      return true;
    }
    return false;
  }

  int fd_;
  std::string port_;
  std::deque<uint8_t> rx_;
  CanBusState state_;
};

}  // namespace

std::unique_ptr<CanBus> openDmUsb2Can(const nlohmann::json& config) {
  const std::string port = config.value("port", "/dev/ttyACM0");
  const speed_t baud = baudConstant(config.value("baud", 921600));
  if (baud == 0) {
    std::cerr << "dm_usb2can: unsupported baud " << config.value("baud", 0) << '\n';
    return nullptr;
  }
  const int fd = ::open(port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd < 0) {
    std::cerr << "dm_usb2can: cannot open " << port << ": " << std::strerror(errno)
              << " (on WSL attach the adapter with usbipd; the user needs the dialout group)\n";
    return nullptr;
  }
  termios tio{};
  ::tcgetattr(fd, &tio);
  ::cfmakeraw(&tio);
  ::cfsetispeed(&tio, baud);
  ::cfsetospeed(&tio, baud);
  tio.c_cflag |= (CLOCAL | CREAD);
  tio.c_cflag &= ~(PARENB | CSTOPB | CSIZE);
  tio.c_cflag |= CS8;
  tio.c_cc[VMIN] = 0;
  tio.c_cc[VTIME] = 0;
  ::tcflush(fd, TCIOFLUSH);
  if (::tcsetattr(fd, TCSANOW, &tio) != 0) {
    std::cerr << "dm_usb2can: cannot configure " << port << ": " << std::strerror(errno) << '\n';
    ::close(fd);
    return nullptr;
  }
  return std::make_unique<DmUsb2CanBus>(fd, port);
}

}  // namespace motorlab

MOTORLAB_CAN_EXPORT_BUS(motorlab::openDmUsb2Can)

#endif  // _WIN32
