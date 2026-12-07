#include "core/lifecycle.h"

#include <chrono>
#include <cmath>
#include <iostream>

namespace motorlab {

const char* lifecycleName(LifecycleState s) {
  switch (s) {
    case LifecycleState::Offline: return "offline";
    case LifecycleState::Configuring: return "configuring";
    case LifecycleState::Standby: return "standby";
    case LifecycleState::Starting: return "starting";
    case LifecycleState::Operational: return "operational";
    case LifecycleState::Stopping: return "stopping";
    case LifecycleState::Fault: return "fault";
  }
  return "unknown";
}

bool Lifecycle::allowed(LifecycleState from, LifecycleState to) {
  using S = LifecycleState;
  if (to == S::Offline) return true;                       // close / lost: from anywhere
  if (to == S::Fault) return from != S::Offline;           // a fault needs a device that answers
  switch (from) {
    case S::Offline: return to == S::Configuring;
    case S::Configuring: return to == S::Standby;
    case S::Standby: return to == S::Starting || to == S::Configuring;  // start; reconfigure
    case S::Starting: return to == S::Operational || to == S::Standby;  // started; did not start
    case S::Operational: return to == S::Stopping || to == S::Standby;  // stop; the device dropped its output
    case S::Stopping: return to == S::Standby;
    case S::Fault: return to == S::Standby;                             // reset
  }
  return false;
}

Lifecycle::Lifecycle(LifecycleSteps& steps, std::string name) : steps_(steps), name_(std::move(name)) {}

double Lifecycle::now() const {
  if (clock_) return clock_();
  return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

void Lifecycle::go(LifecycleState to, const std::string& reason) {
  if (!allowed(state_, to)) {  // a bug in the flow itself, never a device's doing
    std::cerr << "lifecycle " << name_ << ": " << lifecycleName(state_) << " -> " << lifecycleName(to)
              << " is not a transition of the flow\n";
    return;
  }
  const Transition t{now(), state_, to, reason};
  state_ = to;
  reason_ = reason;
  history_.push_back(t);
  if (history_.size() > 64) history_.pop_front();
  for (const auto& o : observers_) o(t);
}

bool Lifecycle::connect() {
  if (state_ != LifecycleState::Offline) {
    reason_ = std::string("connect: already ") + lifecycleName(state_);
    return state_ != LifecycleState::Fault;  // connected already (a fault still needs a reset)
  }
  std::string why;
  if (!steps_.probe(why)) {
    reason_ = "probe failed: " + why;
    return false;
  }
  go(LifecycleState::Configuring, "probe ok" + (why.empty() ? std::string() : ": " + why));
  why.clear();
  if (!steps_.configure(why)) {
    go(LifecycleState::Offline, "configure failed: " + why);
    return false;
  }
  absent_since_ = std::numeric_limits<double>::quiet_NaN();
  go(LifecycleState::Standby, "configured");
  return true;
}

bool Lifecycle::start() {
  if (state_ == LifecycleState::Operational) return true;
  if (state_ == LifecycleState::Fault) {
    if (!auto_reset_) {
      reason_ = "start: in fault (reset first)";
      return false;
    }
    if (!reset()) return false;
  }
  if (state_ != LifecycleState::Standby) {
    reason_ = std::string("start: not from ") + lifecycleName(state_);
    return false;
  }
  go(LifecycleState::Starting, "start requested");
  std::string why;
  if (!steps_.start(why)) {
    const Health h = steps_.health();
    if (h.fault) {
      error_ = h.error;
      go(LifecycleState::Fault, "fault while starting: " + (h.what.empty() ? why : h.what));
    } else {
      go(LifecycleState::Standby, "start failed: " + why);
    }
    return false;
  }
  go(LifecycleState::Operational, "started");
  return true;
}

bool Lifecycle::stop() {
  if (state_ != LifecycleState::Operational) return state_ == LifecycleState::Standby;
  go(LifecycleState::Stopping, "stop requested");
  steps_.stop();
  go(LifecycleState::Standby, "stopped");
  return true;
}

bool Lifecycle::reset() {
  if (state_ != LifecycleState::Fault) return state_ == LifecycleState::Standby;
  std::string why;
  if (!steps_.clearFault(why)) {
    reason_ = "reset failed: " + why;
    return false;
  }
  error_ = 0;
  go(LifecycleState::Standby, "fault reset");
  return true;
}

void Lifecycle::close() {
  if (state_ == LifecycleState::Operational || state_ == LifecycleState::Starting) {
    go(LifecycleState::Stopping, "closing");
    steps_.stop();
    go(LifecycleState::Standby, "stopped");
  } else if (state_ == LifecycleState::Fault) {
    steps_.stop();  // make sure the output is off
  }
  if (state_ != LifecycleState::Offline) {
    steps_.shutdown();
    go(LifecycleState::Offline, "closed");
  }
}

void Lifecycle::observe(const Health& h) {
  if (state_ == LifecycleState::Offline || state_ == LifecycleState::Configuring) return;
  const double t = now();
  if (!h.present) {
    if (std::isnan(absent_since_)) absent_since_ = t;
    if (t - absent_since_ >= lost_after_) {
      if (state_ == LifecycleState::Operational) steps_.stop();
      go(LifecycleState::Offline, "lost: no reply for " + std::to_string(t - absent_since_) + " s");
    }
    return;
  }
  absent_since_ = std::numeric_limits<double>::quiet_NaN();
  if (h.fault && state_ != LifecycleState::Fault) {
    error_ = h.error;
    go(LifecycleState::Fault, h.what.empty() ? "device fault " + std::to_string(h.error) : h.what);
    return;
  }
  if (state_ == LifecycleState::Operational && !h.output_on) {
    go(LifecycleState::Standby, "the device turned its output off");
  }
}

}  // namespace motorlab
