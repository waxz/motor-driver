// CAN adapter: simulated devices in this process (sim/sim_can_bus.h): every device of the config gets
// a simulated twin that answers like its firmware. For the simulation in its own process, see the
// "shm" adapter and motorlab_can_sim_server.
//
//   {"bus": "sim", "time_scale": 1, "drop": 0.0}     (the devices come from the system's "devices")

#include "drivers/can/adapters/export_can_bus.h"
#include "sim/sim_can_bus.h"

namespace {
std::unique_ptr<motorlab::CanBus> openSimPlugin(const nlohmann::json& config) { return motorlab::openSimCanBus(config); }
}  // namespace

MOTORLAB_CAN_EXPORT_BUS(openSimPlugin)
