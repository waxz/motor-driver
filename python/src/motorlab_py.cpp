// Python bindings of motorlab's existing C++ API (pybind11): the actuator API and its types, the
// safety guard, the device lifecycle, the sensor API, the algorithms (estimation, online
// identification, trajectories), the Damiao protocol facts and the Damiao driver.
// CANopen and the CAN stack are not bound yet.
//
//   import motorlab as ml
//   drv = ml.open_driver({"driver": "damiao", "port": "/dev/ttyACM0",
//                         "motors": [{"name": "joint1", "type": "DM4310", "id": 1, "master": 0x11}]})
//   with drv:                                   # every motor disabled on exit
//       drv.enable(0)
//       c = ml.Command(mode=ml.Mode.Impedance, position=0.3, kp=20, kd=0.5)
//       while ...:
//           f = drv.send(0, c)                  # the GIL is released while the driver talks to the bus
//           drv.wait(0.002)

#include "algorithms/estimation.h"
#include "algorithms/online_identification.h"
#include "algorithms/trajectory.h"
#include "core/actuator.h"
#include "core/lifecycle.h"
#include "core/safety.h"
#include "core/sensor.h"
#include "core/types.h"
#include "drivers/damiao/damiao_driver.h"
#include "drivers/damiao/damiao_protocol.h"

#include <nlohmann/json.hpp>
#include <pybind11/functional.h>
#include <pybind11/pybind11.h>
#include <pybind11/stl.h>

#include <cmath>
#include <iostream>
#include <sstream>
#include <string>

namespace py = pybind11;
using namespace motorlab;

namespace {

// A dict (or anything json.dumps takes) as nlohmann::json
nlohmann::json toJson(const py::object& value) {
  const std::string text = py::module_::import("json").attr("dumps")(value).cast<std::string>();
  return nlohmann::json::parse(text);
}

// Runs `f` with std::cerr captured: the drivers report why they failed there
template <class F>
auto capturingCerr(F&& f, std::string& captured) {
  std::ostringstream buffer;
  std::streambuf* old = std::cerr.rdbuf(buffer.rdbuf());
  struct Restore {
    std::streambuf* old;
    ~Restore() { std::cerr.rdbuf(old); }
  } restore{old};
  auto result = f();
  captured = buffer.str();
  return result;
}

// A struct from keyword arguments: T(field=value, ...); unknown names raise AttributeError
template <class T>
T fromKwargs(const py::kwargs& kwargs) {
  T value;
  py::object view = py::cast(&value, py::return_value_policy::reference);
  for (const auto& item : kwargs) {
    if (!py::hasattr(view, item.first)) {
      throw py::attribute_error(std::string(py::type::of(view).attr("__name__").cast<std::string>()) +
                                " has no field '" + item.first.cast<std::string>() + "'");
    }
    py::setattr(view, item.first, item.second);
  }
  return value;
}

std::string num(double x) {
  std::ostringstream s;
  s << x;
  return s.str();
}

// Python subclasses of the abstract interfaces
class PyActuatorDriver : public ActuatorDriver {
public:
  size_t size() const override { PYBIND11_OVERRIDE_PURE(size_t, ActuatorDriver, size, ); }
  std::string name(size_t motor) const override { PYBIND11_OVERRIDE_PURE(std::string, ActuatorDriver, name, motor); }
  std::string model(size_t motor) const override { PYBIND11_OVERRIDE_PURE(std::string, ActuatorDriver, model, motor); }
  bool enable(size_t motor) override { PYBIND11_OVERRIDE_PURE(bool, ActuatorDriver, enable, motor); }
  void disable(size_t motor) override { PYBIND11_OVERRIDE_PURE(void, ActuatorDriver, disable, motor); }
  Feedback send(size_t motor, const Command& command) override {
    PYBIND11_OVERRIDE_PURE(Feedback, ActuatorDriver, send, motor, command);
  }
  Feedback read(size_t motor) override { PYBIND11_OVERRIDE_PURE(Feedback, ActuatorDriver, read, motor); }
  double now() override { PYBIND11_OVERRIDE_PURE(double, ActuatorDriver, now, ); }
  void wait(double dt) override { PYBIND11_OVERRIDE_PURE(void, ActuatorDriver, wait, dt); }
};

class PySensorDriver : public SensorDriver {
public:
  size_t size() const override { PYBIND11_OVERRIDE_PURE(size_t, SensorDriver, size, ); }
  std::string name(size_t sensor) const override { PYBIND11_OVERRIDE_PURE(std::string, SensorDriver, name, sensor); }
  std::string kind(size_t sensor) const override { PYBIND11_OVERRIDE_PURE(std::string, SensorDriver, kind, sensor); }
  SensorReading read(size_t sensor) override { PYBIND11_OVERRIDE_PURE(SensorReading, SensorDriver, read, sensor); }
  double now() override { PYBIND11_OVERRIDE_PURE(double, SensorDriver, now, ); }
};

// LifecycleSteps returns `why` through a reference; in Python a step returns True / False, or
// (ok, why)
class PyLifecycleSteps : public LifecycleSteps {
public:
  bool probe(std::string& why) override { return call("probe", why); }
  bool configure(std::string& why) override { return call("configure", why); }
  bool start(std::string& why) override { return call("start", why); }
  void stop() override { PYBIND11_OVERRIDE_PURE(void, LifecycleSteps, stop, ); }
  bool clearFault(std::string& why) override { return call("clear_fault", why); }
  void shutdown() override { PYBIND11_OVERRIDE(void, LifecycleSteps, shutdown, ); }
  Health health() override { PYBIND11_OVERRIDE_PURE(Health, LifecycleSteps, health, ); }

private:
  bool call(const char* method, std::string& why) {
    py::gil_scoped_acquire gil;
    py::function f = py::get_override(static_cast<const LifecycleSteps*>(this), method);
    if (!f) {
      throw std::runtime_error(std::string("LifecycleSteps subclass must define ") + method + "()");
    }
    py::object r = f();
    if (py::isinstance<py::tuple>(r)) {
      auto t = r.cast<py::tuple>();
      if (t.size() > 1 && !t[1].is_none()) why = py::str(t[1]).cast<std::string>();
      return t.size() > 0 && t[0].cast<bool>();
    }
    return r.cast<bool>();
  }
};

const char* modeEnumName(Mode mode) {
  switch (mode) {
    case Mode::Torque: return "Torque";
    case Mode::Impedance: return "Impedance";
    case Mode::Velocity: return "Velocity";
    case Mode::VelocityDirect: return "VelocityDirect";
    case Mode::PositionProfile: return "PositionProfile";
    case Mode::PositionDirect: return "PositionDirect";
  }
  return "Torque";
}

std::string commandRepr(const Command& c) {
  std::string s = std::string("Command(mode=Mode.") + modeEnumName(c.mode) + ", position=" + num(c.position) +
                  ", velocity=" + num(c.velocity) + ", torque=" + num(c.torque) + ", kp=" + num(c.kp) +
                  ", kd=" + num(c.kd);
  if (std::isfinite(c.torque_limit)) s += ", torque_limit=" + num(c.torque_limit);
  return s + ")";
}

std::string feedbackRepr(const Feedback& f) {
  std::string s = "Feedback(position=" + num(f.position) + ", velocity=" + num(f.velocity) +
                  ", torque=" + num(f.torque) + ", enabled=" + (f.enabled ? "True" : "False");
  if (f.error) s += ", error=" + std::to_string(f.error);
  if (f.timed_out) s += ", timed_out=True";
  if (f.rejected) s += ", rejected=True";
  if (f.stale) s += ", stale=True";
  return s + ")";
}

std::unique_ptr<ActuatorDriver> openOrRaise(const std::function<std::unique_ptr<ActuatorDriver>()>& open,
                                            const std::string& what) {
  std::string why;
  std::unique_ptr<ActuatorDriver> driver;
  {
    py::gil_scoped_release release;
    driver = capturingCerr(open, why);
  }
  if (!driver) {
    while (!why.empty() && (why.back() == '\n' || why.back() == ' ')) why.pop_back();
    throw std::runtime_error("cannot open " + what + (why.empty() ? std::string() : ": " + why));
  }
  return driver;
}

}  // namespace

PYBIND11_MODULE(_motorlab, m) {
  m.doc() = "motorlab: one actuator API for real and simulated motors (Python bindings of the C++ library)";

  // ---- types (core/types.h) -------------------------------------------------------------------
  py::enum_<Mode>(m, "Mode", "Control modes; vendors map theirs onto these (Damiao MIT -> Impedance)")
      .value("Torque", Mode::Torque)
      .value("Impedance", Mode::Impedance)
      .value("Velocity", Mode::Velocity)
      .value("VelocityDirect", Mode::VelocityDirect)
      .value("PositionProfile", Mode::PositionProfile)
      .value("PositionDirect", Mode::PositionDirect);
  m.def("mode_name", &modeName);
  m.def("mode_from_name", [](const std::string& name) -> py::object {
    Mode mode;
    if (!modeFromName(name, mode)) return py::none();
    return py::cast(mode);
  }, "The Mode of this name, or None");

  py::class_<Command>(m, "Command", "A command for one motor (SI units)")
      .def(py::init([](const py::kwargs& kw) { return fromKwargs<Command>(kw); }))
      .def_readwrite("mode", &Command::mode)
      .def_readwrite("position", &Command::position)
      .def_readwrite("velocity", &Command::velocity)
      .def_readwrite("torque", &Command::torque)
      .def_readwrite("kp", &Command::kp)
      .def_readwrite("kd", &Command::kd)
      .def_readwrite("torque_limit", &Command::torque_limit)
      .def("__repr__", &commandRepr);

  py::class_<Feedback>(m, "Feedback", "What a drive reports (output side, SI)")
      .def(py::init([](const py::kwargs& kw) { return fromKwargs<Feedback>(kw); }))
      .def_readwrite("position", &Feedback::position)
      .def_readwrite("velocity", &Feedback::velocity)
      .def_readwrite("torque", &Feedback::torque)
      .def_readwrite("enabled", &Feedback::enabled)
      .def_readwrite("timed_out", &Feedback::timed_out)
      .def_readwrite("error", &Feedback::error)
      .def_readwrite("rejected", &Feedback::rejected)
      .def_readwrite("stale", &Feedback::stale)
      .def_readwrite("temperature_mos", &Feedback::temperature_mos)
      .def_readwrite("temperature_rotor", &Feedback::temperature_rotor)
      .def_readwrite("time", &Feedback::time)
      .def("__repr__", &feedbackRepr);

  py::class_<Bench>(m, "Bench", "A known load: an arm with an added mass, q = 0 hanging")
      .def(py::init([](const py::kwargs& kw) { return fromKwargs<Bench>(kw); }))
      .def_static("pendulum", &Bench::pendulum, py::arg("mass"), py::arg("length"), py::arg("arm_mass") = 0.0)
      .def_readwrite("mass", &Bench::mass)
      .def_readwrite("length", &Bench::length)
      .def_readwrite("arm_mass", &Bench::arm_mass)
      .def_readwrite("extra_inertia", &Bench::extra_inertia)
      .def("inertia", &Bench::inertia)
      .def("gravity_torque", &Bench::gravityTorque);

  // ---- actuator API (core/actuator.h) ---------------------------------------------------------
  py::class_<ActuatorDriver, PyActuatorDriver>(m, "ActuatorDriver",
      "The unified actuator API. open_driver() gives a C++ driver; subclass it to write one in Python.")
      .def(py::init<>())
      .def("size", &ActuatorDriver::size)
      .def("__len__", &ActuatorDriver::size)
      .def("name", &ActuatorDriver::name, py::arg("motor"))
      .def("model", &ActuatorDriver::model, py::arg("motor"))
      .def("enable", &ActuatorDriver::enable, py::arg("motor"), py::call_guard<py::gil_scoped_release>())
      .def("disable", &ActuatorDriver::disable, py::arg("motor"), py::call_guard<py::gil_scoped_release>())
      .def("send", &ActuatorDriver::send, py::arg("motor"), py::arg("command"),
           py::call_guard<py::gil_scoped_release>(), "Sends the command and returns the drive's reply")
      .def("read", &ActuatorDriver::read, py::arg("motor"), py::call_guard<py::gil_scoped_release>(),
           "The latest state, without a new command")
      .def("now", &ActuatorDriver::now, "s, monotonic (wall clock on hardware)")
      .def("wait", &ActuatorDriver::wait, py::arg("dt"), py::call_guard<py::gil_scoped_release>(),
           "Paces a loop: returns `dt` after the previous wait")
      .def("names", [](ActuatorDriver& d) {
        std::vector<std::string> out;
        for (size_t i = 0; i < d.size(); ++i) out.push_back(d.name(i));
        return out;
      }, "Every motor's name, in order")
      .def("__enter__", [](py::object self) { return self; })
      .def("__exit__", [](ActuatorDriver& d, const py::args&) {
        py::gil_scoped_release release;
        for (size_t i = 0; i < d.size(); ++i) d.disable(i);
        return false;
      }, "Disables every motor");

  py::class_<DamiaoDriver, ActuatorDriver>(m, "DamiaoDriver", "Damiao motors through the DM USB-CAN serial adapter")
      .def_static("open", [](const py::object& config) -> std::unique_ptr<ActuatorDriver> {
        const nlohmann::json c = toJson(config);
        return openOrRaise([&] { return std::unique_ptr<ActuatorDriver>(DamiaoDriver::open(c)); }, "the Damiao driver");
      }, py::arg("config"),
      "config: {port, baud (921600), motors: [{name, type (\"DM4310\"...), id, master}]}");

  m.def("open_driver", [](const py::object& config) {
    const nlohmann::json c = toJson(config);
    return openOrRaise([&] { return openDriver(c); }, "driver \"" + c.value("driver", std::string()) + "\"");
  }, py::arg("config"), "A driver from a config dict: {\"driver\": \"damiao\", ...}. RuntimeError if it fails.");
  m.def("open_driver_file", [](const std::string& path) {
    return openOrRaise([&] { return openDriverFile(path); }, path);
  }, py::arg("path"), "A driver from a JSON config file");
  m.def("registered_drivers", &registeredDrivers, "The driver names open_driver knows");

  // ---- safety (core/safety.h) -----------------------------------------------------------------
  py::class_<SafetyLimits>(m, "SafetyLimits", "A motor's safety envelope (see SafetyGuard)")
      .def(py::init([](const py::kwargs& kw) { return fromKwargs<SafetyLimits>(kw); }))
      .def_readwrite("position_min", &SafetyLimits::position_min)
      .def_readwrite("position_max", &SafetyLimits::position_max)
      .def_readwrite("max_velocity", &SafetyLimits::max_velocity)
      .def_readwrite("max_torque", &SafetyLimits::max_torque)
      .def_readwrite("margin", &SafetyLimits::margin)
      .def_readwrite("overshoot", &SafetyLimits::overshoot)
      .def_readwrite("trip_factor", &SafetyLimits::trip_factor)
      .def_readwrite("hard_factor", &SafetyLimits::hard_factor)
      .def_readwrite("stop_timeout", &SafetyLimits::stop_timeout)
      .def_readwrite("stop_damping", &SafetyLimits::stop_damping)
      .def_readwrite("velocity_knee", &SafetyLimits::velocity_knee)
      .def_readwrite("lookahead", &SafetyLimits::lookahead)
      .def_readwrite("limit_torque", &SafetyLimits::limit_torque)
      .def("valid", &SafetyLimits::valid)
      .def("center", &SafetyLimits::center)
      .def("half_range", &SafetyLimits::halfRange)
      .def("damping", &SafetyLimits::damping);

  py::enum_<SafetyState>(m, "SafetyState")
      .value("Ok", SafetyState::Ok)
      .value("SoftStop", SafetyState::SoftStop)
      .value("HardStop", SafetyState::HardStop);
  m.def("safety_state_name", &safetyStateName);

  py::class_<SafetyGuard>(m, "SafetyGuard",
      "Between a controller and the driver every tick:\n"
      "    safe = guard.apply(command, feedback, driver.now())\n"
      "    driver.disable(i) if guard.hard_stop() else driver.send(i, safe)")
      .def(py::init<const SafetyLimits&>(), py::arg("limits"))
      .def("limits", &SafetyGuard::limits)
      .def("apply", &SafetyGuard::apply, py::arg("command"), py::arg("feedback"),
           py::arg("now") = std::numeric_limits<double>::quiet_NaN())
      .def("state", &SafetyGuard::state)
      .def("ok", &SafetyGuard::ok)
      .def("hard_stop", &SafetyGuard::hardStop)
      .def("reason", &SafetyGuard::reason)
      .def("stop_command", &SafetyGuard::stopCommand, py::arg("mode"), py::arg("feedback"))
      .def("set_limit_torque", &SafetyGuard::setLimitTorque, py::arg("on"));

  // ---- lifecycle (core/lifecycle.h) -----------------------------------------------------------
  py::enum_<LifecycleState>(m, "LifecycleState")
      .value("Offline", LifecycleState::Offline)
      .value("Configuring", LifecycleState::Configuring)
      .value("Standby", LifecycleState::Standby)
      .value("Starting", LifecycleState::Starting)
      .value("Operational", LifecycleState::Operational)
      .value("Stopping", LifecycleState::Stopping)
      .value("Fault", LifecycleState::Fault);
  m.def("lifecycle_name", &lifecycleName);

  py::class_<Health>(m, "Health", "What a device reports about itself")
      .def(py::init([](const py::kwargs& kw) { return fromKwargs<Health>(kw); }))
      .def_readwrite("present", &Health::present)
      .def_readwrite("fault", &Health::fault)
      .def_readwrite("error", &Health::error)
      .def_readwrite("output_on", &Health::output_on)
      .def_readwrite("what", &Health::what);

  py::class_<LifecycleSteps, PyLifecycleSteps>(m, "LifecycleSteps",
      "The steps a device binds to the flow. In Python, probe / configure / start / clear_fault return\n"
      "True, False or (ok, why); stop() and health() as in C++; shutdown() is optional.")
      .def(py::init<>());

  py::class_<Lifecycle::Transition>(m, "Transition")
      .def_readonly("time", &Lifecycle::Transition::time)
      .def_readonly("from_state", &Lifecycle::Transition::from)
      .def_readonly("to_state", &Lifecycle::Transition::to)
      .def_readonly("reason", &Lifecycle::Transition::reason)
      .def("__repr__", [](const Lifecycle::Transition& t) {
        return std::string("Transition(") + lifecycleName(t.from) + " -> " + lifecycleName(t.to) + ": " + t.reason + ")";
      });

  py::class_<Lifecycle>(m, "Lifecycle", "The standard state flow of a device (Offline, Standby, Operational, Fault ...)")
      .def(py::init<LifecycleSteps&, std::string>(), py::arg("steps"), py::arg("name"), py::keep_alive<1, 2>())
      .def("connect", &Lifecycle::connect)
      .def("start", &Lifecycle::start)
      .def("stop", &Lifecycle::stop)
      .def("reset", &Lifecycle::reset)
      .def("close", &Lifecycle::close)
      .def("observe", &Lifecycle::observe, py::arg("health"))
      .def("state", &Lifecycle::state)
      .def("is_", &Lifecycle::is, py::arg("state"))
      .def("operational", &Lifecycle::operational)
      .def("commandable", &Lifecycle::commandable)
      .def("reason", &Lifecycle::reason)
      .def("error", &Lifecycle::error)
      .def("history", [](const Lifecycle& l) {
        return std::vector<Lifecycle::Transition>(l.history().begin(), l.history().end());
      })
      .def("name", &Lifecycle::name)
      .def("on_transition", &Lifecycle::onTransition, py::arg("observer"))
      .def("set_auto_reset", &Lifecycle::setAutoReset, py::arg("on"))
      .def("set_lost_after", &Lifecycle::setLostAfter, py::arg("seconds"))
      .def("set_clock", &Lifecycle::setClock, py::arg("clock"))
      .def_static("allowed", &Lifecycle::allowed, py::arg("from_state"), py::arg("to_state"));

  // ---- sensors (core/sensor.h) ----------------------------------------------------------------
  py::class_<SensorReading>(m, "SensorReading")
      .def(py::init([](const py::kwargs& kw) { return fromKwargs<SensorReading>(kw); }))
      .def_readwrite("position", &SensorReading::position)
      .def_readwrite("velocity", &SensorReading::velocity)
      .def_readwrite("time", &SensorReading::time)
      .def_readwrite("stale", &SensorReading::stale)
      .def_readwrite("error", &SensorReading::error);

  py::class_<SensorDriver, PySensorDriver>(m, "SensorDriver", "The unified sensor API (subclass it in Python)")
      .def(py::init<>())
      .def("size", &SensorDriver::size)
      .def("name", &SensorDriver::name, py::arg("sensor"))
      .def("kind", &SensorDriver::kind, py::arg("sensor"))
      .def("read", &SensorDriver::read, py::arg("sensor"))
      .def("now", &SensorDriver::now);

  // ---- algorithms -----------------------------------------------------------------------------
  py::class_<Derivatives>(m, "Derivatives")
      .def_readonly("position", &Derivatives::position)
      .def_readonly("velocity", &Derivatives::velocity)
      .def_readonly("acceleration", &Derivatives::acceleration);
  m.def("estimate_derivatives", &estimateDerivatives, py::arg("t"), py::arg("q"), py::arg("half_window"),
        "Zero-phase position, velocity and acceleration: a quadratic fit over t +- half_window at every sample");

  py::class_<TrackingObserver>(m, "TrackingObserver", "Second-order tracking loop (PLL) on a measured position")
      .def(py::init<double, double>(), py::arg("bandwidth_hz") = 50.0, py::arg("damping") = 1.0)
      .def("reset", &TrackingObserver::reset, py::arg("position"), py::arg("velocity") = 0.0)
      .def("update", &TrackingObserver::update, py::arg("measured_position"), py::arg("dt"), py::arg("acceleration") = 0.0)
      .def("position", &TrackingObserver::position)
      .def("velocity", &TrackingObserver::velocity)
      .def("set_bandwidth", &TrackingObserver::setBandwidth, py::arg("bandwidth_hz"), py::arg("damping") = 1.0);

  py::class_<KinematicTracker>(m, "KinematicTracker", "Third-order tracker: position, velocity, acceleration")
      .def(py::init<double>(), py::arg("bandwidth_hz") = 30.0)
      .def("reset", &KinematicTracker::reset, py::arg("position"), py::arg("velocity") = 0.0, py::arg("acceleration") = 0.0)
      .def("update", &KinematicTracker::update, py::arg("measured_position"), py::arg("dt"))
      .def("position", &KinematicTracker::position)
      .def("velocity", &KinematicTracker::velocity)
      .def("acceleration", &KinematicTracker::acceleration)
      .def("set_bandwidth", &KinematicTracker::setBandwidth, py::arg("bandwidth_hz"));

  py::class_<OnlineDynamicsEstimator> est(m, "OnlineDynamicsEstimator",
      "Recursive least squares on tau = J a + Gs sin q + Gc cos q + coulomb sign v + viscous v + bias");
  py::class_<OnlineDynamicsEstimator::Options>(est, "Options")
      .def(py::init([](const py::kwargs& kw) { return fromKwargs<OnlineDynamicsEstimator::Options>(kw); }))
      .def_readwrite("forgetting", &OnlineDynamicsEstimator::Options::forgetting)
      .def_readwrite("initial_covariance", &OnlineDynamicsEstimator::Options::initial_covariance)
      .def_readwrite("max_covariance_trace", &OnlineDynamicsEstimator::Options::max_covariance_trace)
      .def_readwrite("min_speed", &OnlineDynamicsEstimator::Options::min_speed)
      .def_readwrite("sign_smoothing", &OnlineDynamicsEstimator::Options::sign_smoothing)
      .def_readwrite("filter_bandwidth", &OnlineDynamicsEstimator::Options::filter_bandwidth)
      .def_readwrite("inertia", &OnlineDynamicsEstimator::Options::inertia)
      .def_readwrite("gravity", &OnlineDynamicsEstimator::Options::gravity)
      .def_readwrite("coulomb", &OnlineDynamicsEstimator::Options::coulomb)
      .def_readwrite("viscous", &OnlineDynamicsEstimator::Options::viscous)
      .def_readwrite("bias", &OnlineDynamicsEstimator::Options::bias);
  py::class_<OnlineDynamicsEstimator::Estimate>(est, "Estimate")
      .def_readonly("inertia", &OnlineDynamicsEstimator::Estimate::inertia)
      .def_readonly("gravity_amplitude", &OnlineDynamicsEstimator::Estimate::gravity_amplitude)
      .def_readonly("gravity_phase", &OnlineDynamicsEstimator::Estimate::gravity_phase)
      .def_readonly("coulomb", &OnlineDynamicsEstimator::Estimate::coulomb)
      .def_readonly("viscous", &OnlineDynamicsEstimator::Estimate::viscous)
      .def_readonly("bias", &OnlineDynamicsEstimator::Estimate::bias)
      .def_readonly("residual_rms", &OnlineDynamicsEstimator::Estimate::residual_rms)
      .def_readonly("samples", &OnlineDynamicsEstimator::Estimate::samples);
  est.def(py::init<>())
      .def(py::init<const OnlineDynamicsEstimator::Options&>(), py::arg("options"))
      .def("reset", &OnlineDynamicsEstimator::reset)
      .def("update", &OnlineDynamicsEstimator::update, py::arg("q"), py::arg("v"), py::arg("torque"), py::arg("dt"))
      .def("update_with_acceleration", &OnlineDynamicsEstimator::updateWithAcceleration,
           py::arg("q"), py::arg("v"), py::arg("a"), py::arg("torque"))
      .def("estimate", &OnlineDynamicsEstimator::estimate)
      .def("predict_torque", &OnlineDynamicsEstimator::predictTorque, py::arg("q"), py::arg("v"), py::arg("a"))
      .def("gravity_torque", &OnlineDynamicsEstimator::gravityTorque, py::arg("q"))
      .def("friction_torque", &OnlineDynamicsEstimator::frictionTorque, py::arg("v"));

  py::enum_<ProfileShape>(m, "ProfileShape")
      .value("Sine", ProfileShape::Sine)
      .value("MultiSine", ProfileShape::MultiSine)
      .value("Chirp", ProfileShape::Chirp);
  py::class_<ProfileSpec>(m, "ProfileSpec")
      .def(py::init([](const py::kwargs& kw) { return fromKwargs<ProfileSpec>(kw); }))
      .def_readwrite("shape", &ProfileSpec::shape)
      .def_readwrite("frequency", &ProfileSpec::frequency)
      .def_readwrite("f_min", &ProfileSpec::f_min)
      .def_readwrite("f_max", &ProfileSpec::f_max)
      .def_readwrite("duration", &ProfileSpec::duration)
      .def_readwrite("fade", &ProfileSpec::fade);
  py::class_<ProfilePoint>(m, "ProfilePoint")
      .def(py::init<>())
      .def_readwrite("value", &ProfilePoint::value)
      .def_readwrite("rate", &ProfilePoint::rate)
      .def_readwrite("acceleration", &ProfilePoint::acceleration)
      .def("__repr__", [](const ProfilePoint& p) {
        return "ProfilePoint(value=" + num(p.value) + ", rate=" + num(p.rate) + ", acceleration=" + num(p.acceleration) + ")";
      });
  py::class_<ExcitationProfile>(m, "ExcitationProfile", "C2-smooth excitation, normalized |value| <= 1")
      .def(py::init<const ProfileSpec&>(), py::arg("spec"))
      .def("spec", &ExcitationProfile::spec)
      .def("at", &ExcitationProfile::at, py::arg("t"))
      .def("max_rate", &ExcitationProfile::maxRate)
      .def("max_acceleration", &ExcitationProfile::maxAcceleration)
      .def("lowest_frequency", &ExcitationProfile::lowestFrequency);
  m.def("minimum_jerk", &minimumJerk, py::arg("start"), py::arg("end"), py::arg("duration"), py::arg("t"));
  m.def("minimum_jerk_duration", &minimumJerkDuration, py::arg("distance"), py::arg("max_velocity"));
  py::class_<Keyframe>(m, "Keyframe")
      .def(py::init([](double t, double x, double rate) { return Keyframe{t, x, rate}; }),
           py::arg("t"), py::arg("x"), py::arg("rate") = 0.0)
      .def_readwrite("t", &Keyframe::t)
      .def_readwrite("x", &Keyframe::x)
      .def_readwrite("rate", &Keyframe::rate);
  m.def("cubic_interpolate", &cubicInterpolate, py::arg("keyframes"), py::arg("t"));

  py::enum_<BamShape>(m, "BamShape")
      .value("LiftAndDrop", BamShape::LiftAndDrop)
      .value("SinTimeSquare", BamShape::SinTimeSquare)
      .value("UpAndDown", BamShape::UpAndDown)
      .value("HalfSine", BamShape::HalfSine)
      .value("Steps", BamShape::Steps)
      .value("SinSin", BamShape::SinSin)
      .value("Nothing", BamShape::Nothing);
  m.def("bam_name", &bamName);
  m.def("bam_shapes", &bamShapes);
  py::class_<TrajectoryTarget>(m, "TrajectoryTarget")
      .def_readonly("position", &TrajectoryTarget::position)
      .def_readonly("velocity", &TrajectoryTarget::velocity)
      .def_readonly("enabled", &TrajectoryTarget::enabled);
  py::class_<BamTrajectory>(m, "BamTrajectory", "BAM's identification trajectories (Rhoban/bam)")
      .def(py::init<BamShape, double, double>(), py::arg("shape"), py::arg("scale") = 1.0, py::arg("stretch") = 1.0)
      .def("shape", &BamTrajectory::shape)
      .def("duration", &BamTrajectory::duration)
      .def("at", &BamTrajectory::at, py::arg("t"))
      .def("bounds", [](const BamTrajectory& b) {
        double lo = 0, hi = 0, speed = 0;
        b.bounds(lo, hi, speed);
        return py::make_tuple(lo, hi, speed);
      }, "(min_position, max_position, max_speed) over the enabled part")
      .def("releases", &BamTrajectory::releases);

  // ---- Damiao protocol facts (drivers/damiao/damiao_protocol.h) -------------------------------
  py::module_ dm = m.def_submodule("damiao", "Damiao (DM) protocol facts shared by the driver and simulators");
  py::enum_<damiao::Control_Mode>(dm, "ControlMode")
      .value("MIT", damiao::MIT_MODE)
      .value("POS_VEL", damiao::POS_VEL_MODE)
      .value("VEL", damiao::VEL_MODE)
      .value("POS_FORCE", damiao::POS_FORCE_MODE)
      .value("POS_VEL_CSP", damiao::POS_VEL_CSP_MODE)
      .value("VEL_CSP", damiao::VEL_CSP_MODE)
      .value("TORQUE_CSP", damiao::TORQUE_CSP_MODE);
  py::enum_<damiao::DM_Motor_Type> types(dm, "MotorType");
  for (int i = 0; i < damiao::Num_Of_Motor; ++i) {
    const auto t = static_cast<damiao::DM_Motor_Type>(i);
    types.value(damiao::motorTypeName(t), t);
  }
  py::enum_<damiao::DM_REG>(dm, "Register")
      .value("ACC", damiao::ACC).value("DEC", damiao::DEC).value("MAX_SPD", damiao::MAX_SPD)
      .value("TIMEOUT", damiao::TIMEOUT).value("CTRL_MODE", damiao::CTRL_MODE).value("Inertia", damiao::Inertia)
      .value("PMAX", damiao::PMAX).value("VMAX", damiao::VMAX).value("TMAX", damiao::TMAX)
      .value("I_BW", damiao::I_BW).value("KP_ASR", damiao::KP_ASR).value("KI_ASR", damiao::KI_ASR)
      .value("KP_APR", damiao::KP_APR).value("KI_APR", damiao::KI_APR);
  py::enum_<damiao::Motor_Err>(dm, "MotorErr")
      .value("DISABLED", damiao::ERR_DISABLED)
      .value("ENABLED", damiao::ERR_ENABLED)
      .value("COMM_LOST", damiao::ERR_COMM_LOST);
  py::class_<damiao::Limit_param>(dm, "LimitParam", "Ranges of the fixed-point feedback frame")
      .def_readonly("Q_MAX", &damiao::Limit_param::Q_MAX)
      .def_readonly("DQ_MAX", &damiao::Limit_param::DQ_MAX)
      .def_readonly("TAU_MAX", &damiao::Limit_param::TAU_MAX)
      .def("__repr__", [](const damiao::Limit_param& p) {
        return "LimitParam(Q_MAX=" + num(p.Q_MAX) + ", DQ_MAX=" + num(p.DQ_MAX) + ", TAU_MAX=" + num(p.TAU_MAX) + ")";
      });
  dm.def("limit_param", &damiao::limitParam, py::arg("type"));
  dm.def("motor_type_name", &damiao::motorTypeName, py::arg("type"));
  dm.def("motor_type_from_name", [](const std::string& name) -> py::object {
    damiao::DM_Motor_Type t;
    if (!damiao::motorTypeFromName(name, t)) return py::none();
    return py::cast(t);
  }, py::arg("name"), "The MotorType of this name, or None");
  dm.def("dm_mode", &damiao::dmMode, py::arg("command"), "The DM mode that carries this command");
  dm.def("generic_mode", &damiao::genericMode, py::arg("mode"));
  dm.def("unbiased_feedback", &damiao::unbiasedFeedback, py::arg("sdk_decoded"), py::arg("type"));
  dm.def("pos_force_speed", &damiao::posForceSpeed, py::arg("raw"));
  dm.def("pos_force_torque", &damiao::posForceTorque, py::arg("raw"), py::arg("tau_max"));

  registerDamiaoDriver();  // open_driver({"driver": "damiao", ...})
}
