#include "damiao_driver.h"

#include "damiao_protocol.h"

#include "damiao.h"  // DM SDK

#include <nlohmann/json.hpp>

#include <fcntl.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <chrono>
#include <cmath>
#include <cstring>
#include <iostream>
#include <thread>
#include <vector>

namespace motorlab {

namespace {

speed_t baudConstant(int baud) {
  switch (baud) {
    case 115200: return B115200;
    case 460800: return B460800;
    case 921600: return B921600;
    case 1000000: return B1000000;
    default: return 0;
  }
}

}  // namespace

struct DamiaoDriver::Impl {
  struct Motor {
    std::string name;
    damiao::DM_Motor_Type type;          // motorlab::damiao (protocol)
    std::unique_ptr<::damiao::Motor> sdk;  // ::damiao is the DM SDK
    int mode = -1;  // DM mode the motor is in, -1 unknown
    bool enabled = false;
  };

  std::shared_ptr<SerialPort> serial;
  std::unique_ptr<::damiao::Motor_Control> control;
  std::vector<Motor> motors;
  std::chrono::steady_clock::time_point start = std::chrono::steady_clock::now();
  std::chrono::steady_clock::time_point next_tick = start;

  Feedback feedback(const Motor& m) const {
    const int err = m.sdk->Get_Err();
    Feedback f;
    f.position = m.sdk->Get_Position();
    f.velocity = m.sdk->Get_Velocity();
    f.torque = m.sdk->Get_tau();
    f.enabled = err == damiao::ERR_ENABLED;
    f.timed_out = err == damiao::ERR_COMM_LOST;
    f.error = err;
    return damiao::unbiasedFeedback(f, m.type);  // the SDK's decode reads 1/2 step low
  }

  // Writes the mode register and reads it back. The SDK's own check compares against a cached
  // register value that is never cleared, so it can report a failure for a switch that worked (or
  // the reverse): verify with fresh reads and retry. false: the drive is not in `mode`, and no
  // command for that mode may be sent.
  bool switchMode(Motor& m, damiao::Control_Mode mode) {
    if (m.mode == mode) {
      return true;
    }
    for (int attempt = 0; attempt < 3; ++attempt) {
      control->switchControlMode(*m.sdk, static_cast<::damiao::Control_Mode>(mode));
      for (int read = 0; read < 3; ++read) {
        if (static_cast<int>(control->read_motor_param(*m.sdk, damiao::CTRL_MODE)) == mode) {
          m.mode = mode;
          if (m.enabled) {
            control->enable(*m.sdk);  // stay enabled across the switch
          }
          return true;
        }
      }
    }
    std::cerr << "damiao driver: " << m.name << " did not switch to mode " << mode << '\n';
    m.mode = -1;  // unknown: try again with the next command
    return false;
  }
};

std::unique_ptr<DamiaoDriver> DamiaoDriver::open(const nlohmann::json& config) {
  if (!config.contains("port") || !config["port"].is_string() || !config.contains("motors") ||
      !config["motors"].is_array() || config["motors"].empty()) {
    std::cerr << "damiao driver: config needs \"port\" and a non-empty \"motors\" list\n";
    return nullptr;
  }
  const speed_t baud = baudConstant(config.value("baud", 921600));
  if (baud == 0) {
    std::cerr << "damiao driver: unsupported baud " << config.value("baud", 0) << '\n';
    return nullptr;
  }
  // The SDK's SerialPort calls exit() when the port cannot be opened: check first, so a missing
  // adapter is an error the application can handle, not the end of the process
  const std::string port = config["port"].get<std::string>();
  const int probe = ::open(port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (probe < 0) {
    std::cerr << "damiao driver: cannot open " << port << ": " << std::strerror(errno) << '\n';
    return nullptr;
  }
  ::close(probe);
  auto impl = std::make_unique<Impl>();
  impl->serial = std::make_shared<SerialPort>(port, baud);
  impl->control = std::make_unique<::damiao::Motor_Control>(impl->serial);
  for (const auto& entry : config["motors"]) {
    Impl::Motor m;
    const std::string type = entry.value("type", "");
    if (!damiao::motorTypeFromName(type, m.type)) {
      std::cerr << "damiao driver: unknown motor type \"" << type << "\"\n";
      return nullptr;
    }
    m.name = entry.value("name", "motor" + std::to_string(impl->motors.size()));

    m.sdk = std::make_unique<::damiao::Motor>(static_cast<::damiao::DM_Motor_Type>(m.type), entry.value("id", 1u),
                                              entry.value("master", 0x11u));
    impl->control->addMotor(m.sdk.get());
    impl->motors.push_back(std::move(m));
  }
  return std::unique_ptr<DamiaoDriver>(new DamiaoDriver(std::move(impl)));
}

DamiaoDriver::DamiaoDriver(std::unique_ptr<Impl> impl) : impl_(std::move(impl)) {}

DamiaoDriver::~DamiaoDriver() {
  for (size_t i = 0; i < impl_->motors.size(); ++i) {
    disable(i);
  }
}

size_t DamiaoDriver::size() const {
  return impl_->motors.size();
}

std::string DamiaoDriver::name(size_t motor) const {
  return impl_->motors[motor].name;
}

std::string DamiaoDriver::model(size_t motor) const {
  return damiao::motorTypeName(impl_->motors[motor].type);
}

bool DamiaoDriver::enable(size_t motor) {
  Impl::Motor& m = impl_->motors[motor];
  impl_->control->enable(*m.sdk);
  m.enabled = true;
  return true;
}

void DamiaoDriver::disable(size_t motor) {
  Impl::Motor& m = impl_->motors[motor];
  impl_->control->disable(*m.sdk);
  m.enabled = false;
}

Feedback DamiaoDriver::send(size_t motor, const Command& c) {
  Impl::Motor& m = impl_->motors[motor];

  ::damiao::Motor_Control& control = *impl_->control;
  const damiao::Control_Mode mode = damiao::dmMode(c);
  if (!impl_->switchMode(m, mode)) {  // never send a command in a mode the drive is not in
    Feedback f = read(motor);
    f.rejected = true;
    return f;
  }
  switch (mode) {
    case damiao::MIT_MODE:
      if (c.mode == Mode::Torque) {
        control.control_mit(*m.sdk, 0.0f, 0.0f, 0.0f, 0.0f, float(c.torque));
      } else {
        control.control_mit(*m.sdk, float(c.kp), float(c.kd), float(c.position), float(c.velocity), float(c.torque));
      }
      break;
    case damiao::POS_VEL_MODE:
      control.control_pos_vel(*m.sdk, float(c.position), float(std::abs(c.velocity)));
      break;
    case damiao::POS_FORCE_MODE: {
      const double tau_max = damiao::limitParam(m.type).TAU_MAX;
      control.control_pos_force(*m.sdk, float(c.position), uint16_t(std::min(10000.0, std::abs(c.velocity) * 100.0)),
                                uint16_t(std::clamp(c.torque_limit / tau_max, 0.0, 1.0) * 10000.0));
      break;
    }
    case damiao::VEL_MODE:
      control.control_vel(*m.sdk, float(c.velocity));
      break;
    case damiao::VEL_CSP_MODE:
      control.control_vel_csp(*m.sdk, float(c.velocity));
      break;
    case damiao::POS_VEL_CSP_MODE:
      control.control_pos_vel_csp(*m.sdk, float(c.position), float(c.velocity));
      break;
    case damiao::TORQUE_CSP_MODE:
      control.control_tor_csp(*m.sdk, float(c.torque));
      break;
  }
  return impl_->feedback(m);
}

Feedback DamiaoDriver::read(size_t motor) {
  Impl::Motor& m = impl_->motors[motor];
  impl_->control->refresh_motor_status(*m.sdk);
  return impl_->feedback(m);
}

double DamiaoDriver::now() {
  return std::chrono::duration<double>(std::chrono::steady_clock::now() - impl_->start).count();
}

void DamiaoDriver::wait(double dt) {
  using clock = std::chrono::steady_clock;
  impl_->next_tick += std::chrono::duration_cast<clock::duration>(std::chrono::duration<double>(dt));
  const clock::time_point now = clock::now();
  if (impl_->next_tick < now) {  // late (a stall): restart the cadence instead of bursting
    impl_->next_tick = now;
  }
  std::this_thread::sleep_until(impl_->next_tick);
}

void registerDamiaoDriver() {
  registerDriver("damiao", [](const nlohmann::json& config) -> std::unique_ptr<ActuatorDriver> {
    return DamiaoDriver::open(config);
  });
}

}  // namespace motorlab
