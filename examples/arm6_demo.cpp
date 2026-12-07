// Drive every motor in a config file: connect the USB2CAN adapter, check and enable each motor,
// switch it to impedance (MIT) mode holding where it is, then send commands and print the feedback.
// The C++ twin of arm6_demo.py.
//
//   ./bin/arm6_demo examples/damiao_arm6.json           hold each joint for 3 s
//   ./bin/arm6_demo examples/damiao_arm6.json --move    each joint out by 0.1 rad and back
//
// Every motor is disabled at the end, also on Ctrl+C or a failed check (the driver's destructor).
// Each command goes through a SafetyGuard around the joint's start position; a hard stop disables
// everything.

#include "SignalHandler.hpp"
#include "algorithms/trajectory.h"
#include "core/actuator.h"
#include "core/safety.h"
#include "drivers/damiao/damiao_driver.h"

#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

using namespace motorlab;

int main(int argc, char** argv) {
  if (argc < 2) {
    std::fprintf(stderr, "usage: %s CONFIG.json [--move]\n", argv[0]);
    return 2;
  }
  const bool move = argc > 2 && std::strcmp(argv[2], "--move") == 0;
  const double amplitude = 0.1, kp = 10.0, kd = 0.5, dt = 0.004, max_torque = 3.0;
  SignalHandler::setup();

  // 1. Connect: opens the USB2CAN adapter's serial port and registers each motor
  registerDamiaoDriver();
  std::unique_ptr<ActuatorDriver> drv = openDriverFile(argv[1]);
  if (!drv) return 1;  // the reason is on stderr
  const size_t n = drv->size();
  std::printf("connected: %zu motors:", n);
  for (size_t i = 0; i < n; ++i) std::printf(" %s (%s)", drv->name(i).c_str(), drv->model(i).c_str());
  std::printf("\n");

  // 2. Enable each motor and check it answers: an enabled motor reports state 1
  std::vector<double> q0(n);
  for (size_t i = 0; i < n; ++i) {
    drv->enable(i);
    const Feedback f = drv->read(i);
    if (!f.enabled) {
      std::fprintf(stderr, "%s does not answer as enabled (state %d): check its id, master id and power. Stopping.\n",
                   drv->name(i).c_str(), f.error);
      return 1;  // ~DamiaoDriver disables every motor
    }
    q0[i] = f.position;
    std::printf("  %s enabled at %+.3f rad\n", drv->name(i).c_str(), f.position);
  }

  // 3. Configure: the first impedance command switches each motor to MIT mode (a register write
  //    and read-back, ~0.2 s each); hold the start position
  std::vector<SafetyGuard> guards;
  std::vector<Feedback> last(n);
  for (size_t i = 0; i < n; ++i) {
    Command hold;
    hold.mode = Mode::Impedance;
    hold.position = q0[i];
    hold.kp = kp;
    hold.kd = kd;
    last[i] = drv->send(i, hold);
    if (last[i].rejected) {
      std::fprintf(stderr, "%s did not switch to MIT mode. Stopping.\n", drv->name(i).c_str());
      return 1;
    }
    SafetyLimits limits;
    limits.position_min = q0[i] - (amplitude + 0.2);
    limits.position_max = q0[i] + (amplitude + 0.2);
    limits.margin = 0.05;
    limits.overshoot = 0.05;
    limits.max_velocity = 2.0;
    limits.max_torque = max_torque;
    guards.emplace_back(limits);
  }
  std::printf("all in MIT mode, kp %g, kd %g\n", kp, kd);

  // 4. Command and feedback: out and back on a minimum-jerk path (or hold), every dt
  const double ramp = 1.5, hold_time = 0.5, duration = move ? 2 * ramp + hold_time : 3.0;
  const double t0 = drv->now();
  double next_print = 0.0;
  for (double t = 0.0; t < duration && SignalHandler::keep_running(); t = drv->now() - t0) {
    double offset = 0.0;
    if (move) {
      if (t < ramp) offset = minimumJerk(0.0, amplitude, ramp, t).value;
      else if (t < ramp + hold_time) offset = amplitude;
      else offset = minimumJerk(amplitude, 0.0, ramp, t - ramp - hold_time).value;
    }
    for (size_t i = 0; i < n; ++i) {
      Command c;
      c.mode = Mode::Impedance;
      c.position = q0[i] + offset;
      c.kp = kp;
      c.kd = kd;
      const Command safe = guards[i].apply(c, last[i], drv->now());
      if (guards[i].hardStop()) {
        std::fprintf(stderr, "%s: hard stop (%s): disabling all\n", drv->name(i).c_str(), guards[i].reason().c_str());
        return 1;
      }
      last[i] = drv->send(i, safe);
    }
    if (t >= next_print) {
      next_print += 0.25;
      std::printf("t=%4.2f s  target offset %+.3f rad\n", t, offset);
      for (size_t i = 0; i < n; ++i) {
        const Feedback& f = last[i];
        std::printf("  %4s  offset %+.3f rad  %+6.2f rad/s  %+6.2f N m%s%s\n", drv->name(i).c_str(),
                    f.position - q0[i], f.velocity, f.torque, guards[i].ok() ? "" : "  ",
                    guards[i].ok() ? "" : guards[i].reason().c_str());
      }
    }
    drv->wait(dt);
  }
  drv.reset();  // disables every motor
  std::printf("done: all motors disabled\n");
  return 0;
}
