// The standard state flow every device follows, whatever it is (motor, servo, encoder, I/O node) and
// however it is reached (protocol, bus, SDK). Protocol-free: a device binds the flow to its own
// protocol by implementing the steps (LifecycleSteps); the flow decides which step runs when, which
// transitions are allowed, and records why it is where it is.
//
//                 connect: probe, configure
//   Offline ─────────────────────────────────► Standby ◄──────────────┐
//      ▲                                        │   ▲                  │ reset: clearFault
//      │ close: stop, shutdown (from any)       │   │ stop             │
//      │ lost: the device stopped answering     ▼   │                  │
//      └──────────────────────────────── Operational ───fault────► Fault
//                                    start            (from any state but Offline)
//
//   Offline      not reached yet, or lost (not answering)
//   Configuring  probe ok, being configured (mappings, rates, limits)            (transient)
//   Standby      configured, output off: motors without torque, sensors not streaming
//   Starting     the start step is running                                        (transient)
//   Operational  motors: torque on, commands act; sensors: streaming
//   Stopping     the stop step is running                                         (transient)
//   Fault        the device reported a fault; nothing is commanded until reset
//
// What the device itself reports (health(), after every exchange) moves the flow too:
// a fault -> Fault; not answering for `lost_after` s -> Offline; output dropped by the device while
// Operational (e.g. a drive's own timeout) -> Standby.

#ifndef MOTORLAB_CORE_LIFECYCLE_H
#define MOTORLAB_CORE_LIFECYCLE_H

#include <deque>
#include <vector>
#include <functional>
#include <limits>
#include <string>

namespace motorlab {

enum class LifecycleState { Offline, Configuring, Standby, Starting, Operational, Stopping, Fault };
const char* lifecycleName(LifecycleState state);

// What a device reports about itself (from its latest reply)
struct Health {
  bool present = true;       // it answered recently
  bool fault = false;        // it reports a fault
  int error = 0;             // its error code (0: none)
  bool output_on = false;    // motors: torque enabled; sensors: streaming
  std::string what;          // the fault in words, if known
};

// The steps a device binds to the flow (its protocol's way of doing them). Each returns success;
// on failure `why` says what went wrong (kept as the flow's reason).
class LifecycleSteps {
public:
  virtual ~LifecycleSteps() = default;
  virtual bool probe(std::string& why) = 0;       // is it there, who is it
  virtual bool configure(std::string& why) = 0;   // mappings, rates, limits: ready for Standby
  virtual bool start(std::string& why) = 0;       // output on: enable the drive / start streaming
  virtual void stop() = 0;                        // output off (must not fail)
  virtual bool clearFault(std::string& why) = 0;  // acknowledge / reset the device's fault
  virtual void shutdown() {}                      // release the device (closing)
  virtual Health health() = 0;                    // from the latest reply, no bus traffic
};

class Lifecycle {
public:
  struct Transition {
    double time;
    LifecycleState from, to;
    std::string reason;
  };
  using Observer = std::function<void(const Transition&)>;

  Lifecycle(LifecycleSteps& steps, std::string name);

  // Requests (false: not allowed from here, or the step failed; reason() says which)
  bool connect();  // Offline -> Configuring -> Standby
  bool start();    // Standby -> Starting -> Operational; from Fault with auto_reset: reset first
  bool stop();     // Operational -> Stopping -> Standby (Standby: nothing to do)
  bool reset();    // Fault -> Standby (clearFault)
  void close();    // any -> Offline (stop if needed, shutdown)

  // The device's own report, after every exchange
  void observe(const Health& health);

  LifecycleState state() const { return state_; }
  bool is(LifecycleState s) const { return state_ == s; }
  bool operational() const { return state_ == LifecycleState::Operational; }
  // Commands may be sent (they act only when Operational; Standby lets a device take setpoints)
  bool commandable() const { return state_ == LifecycleState::Standby || state_ == LifecycleState::Operational; }
  const std::string& reason() const { return reason_; }
  int error() const { return error_; }
  const std::deque<Transition>& history() const { return history_; }  // the latest 64
  const std::string& name() const { return name_; }

  void onTransition(Observer observer) { observers_.push_back(std::move(observer)); }
  void setAutoReset(bool on) { auto_reset_ = on; }      // start() from Fault resets first (default true)
  void setLostAfter(double seconds) { lost_after_ = seconds; }  // not answering this long -> Offline (default 0.5)
  void setClock(std::function<double()> clock) { clock_ = std::move(clock); }

  // The transition table: which moves the flow makes
  static bool allowed(LifecycleState from, LifecycleState to);

private:
  void go(LifecycleState to, const std::string& reason);
  double now() const;

  LifecycleSteps& steps_;
  std::string name_;
  LifecycleState state_ = LifecycleState::Offline;
  std::string reason_ = "not connected";
  int error_ = 0;
  bool auto_reset_ = true;
  double lost_after_ = 0.5;
  double absent_since_ = std::numeric_limits<double>::quiet_NaN();
  std::deque<Transition> history_;
  std::vector<Observer> observers_;
  std::function<double()> clock_;
};

}  // namespace motorlab

#endif  // MOTORLAB_CORE_LIFECYCLE_H
