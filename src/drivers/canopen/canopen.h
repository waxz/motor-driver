// CANopen (CiA 301) as CAN frames: the predefined connection set, NMT, SYNC, SDO (expedited and
// segmented), EMCY, heartbeat and PDO packing. Frames only: no state, no transport (canopen_node.h
// keeps a node's state on a CanNetwork; simulated nodes use the server side).
//
// Predefined connection set (node 1..127):
//   NMT 0x000   SYNC 0x080   EMCY 0x080 + node   TPDO1..4 0x180 / 0x280 / 0x380 / 0x480 + node
//   RPDO1..4 0x200 / 0x300 / 0x400 / 0x500 + node   SDO 0x580 + node (server -> client),
//   0x600 + node (client -> server)   heartbeat / boot-up 0x700 + node

#ifndef MOTORLAB_DRIVERS_CANOPEN_CANOPEN_H
#define MOTORLAB_DRIVERS_CANOPEN_CANOPEN_H

#include "drivers/can/can_bus.h"

#include <cstdint>
#include <string>
#include <vector>

namespace motorlab::canopen {

constexpr uint32_t kNmt = 0x000, kSync = 0x080, kEmcy = 0x080, kSdoTx = 0x580, kSdoRx = 0x600, kHeartbeat = 0x700;
inline uint32_t tpdoId(int n, uint8_t node) { return 0x080 + 0x100 * uint32_t(n) + node; }  // n = 1..4
inline uint32_t rpdoId(int n, uint8_t node) { return 0x100 + 0x100 * uint32_t(n) + node; }

// ---- NMT ----
enum class NmtCommand : uint8_t { Start = 0x01, Stop = 0x02, PreOperational = 0x80, ResetNode = 0x81, ResetCommunication = 0x82 };
enum class NmtState : uint8_t { BootUp = 0x00, Stopped = 0x04, Operational = 0x05, PreOperational = 0x7F, Unknown = 0xFF };
const char* nmtStateName(NmtState state);
CanFrame nmtFrame(NmtCommand command, uint8_t node);  // node 0: every node
CanFrame syncFrame();
CanFrame heartbeatFrame(uint8_t node, NmtState state);  // producer side (boot-up: BootUp)
NmtState parseHeartbeat(const CanFrame& frame);

// ---- SDO ----
// Client requests
CanFrame sdoUploadRequest(uint8_t node, uint16_t index, uint8_t sub);
CanFrame sdoUploadSegmentRequest(uint8_t node, bool toggle);
CanFrame sdoDownloadExpedited(uint8_t node, uint16_t index, uint8_t sub, uint32_t value, int size);  // size 1..4
CanFrame sdoAbortFrame(uint32_t cob_base, uint8_t node, uint16_t index, uint8_t sub, uint32_t code);

// What a server answered
struct SdoReply {
  enum Kind { UploadExpedited, UploadSegmented, UploadSegment, DownloadAck, Abort, Other };
  Kind kind = Other;
  uint16_t index = 0;
  uint8_t sub = 0;
  uint32_t value = 0;           // UploadExpedited
  int size = 0;                 // UploadExpedited: bytes (4 if not indicated); UploadSegmented: total (-1 unknown)
  uint32_t abort_code = 0;      // Abort
  bool toggle = false, last = false;  // UploadSegment
  std::vector<uint8_t> data;    // UploadSegment: its bytes
};
SdoReply parseSdoReply(const CanFrame& frame);

// What a client asked (server side, simulated nodes)
struct SdoRequest {
  enum Kind { Upload, UploadSegment, DownloadExpedited, DownloadSegmented, Abort, Other };
  Kind kind = Other;
  uint16_t index = 0;
  uint8_t sub = 0;
  uint32_t value = 0;  // DownloadExpedited
  int size = 0;        // DownloadExpedited: bytes
  bool toggle = false;  // UploadSegment
};
SdoRequest parseSdoRequest(const CanFrame& frame);
CanFrame sdoUploadReply(uint8_t node, uint16_t index, uint8_t sub, uint32_t value, int size);
CanFrame sdoUploadSegmentedInit(uint8_t node, uint16_t index, uint8_t sub, uint32_t total_size);
CanFrame sdoUploadSegmentReply(uint8_t node, bool toggle, const uint8_t* data, int n, bool last);  // n <= 7
CanFrame sdoDownloadAck(uint8_t node, uint16_t index, uint8_t sub);

// Abort codes (CiA 301 table 22)
enum SdoAbort : uint32_t {
  ABORT_TOGGLE = 0x05030000, ABORT_TIMEOUT = 0x05040000, ABORT_COMMAND = 0x05040001,
  ABORT_UNSUPPORTED_ACCESS = 0x06010000, ABORT_WRITE_ONLY = 0x06010001, ABORT_READ_ONLY = 0x06010002,
  ABORT_NO_OBJECT = 0x06020000, ABORT_NOT_MAPPABLE = 0x06040041, ABORT_PDO_LENGTH = 0x06040042,
  ABORT_LENGTH = 0x06070010, ABORT_NO_SUB = 0x06090011, ABORT_VALUE_RANGE = 0x06090030,
  ABORT_GENERAL = 0x08000000, ABORT_DEVICE_STATE = 0x08000022,
};
std::string sdoAbortText(uint32_t code);

// ---- EMCY ----
struct Emergency {
  uint16_t code = 0;          // 0 = error reset / no error
  uint8_t error_register = 0;  // object 0x1001
  uint8_t vendor[5] = {};
  double time = 0.0;
};
Emergency parseEmergency(const CanFrame& frame);
CanFrame emergencyFrame(uint8_t node, uint16_t code, uint8_t error_register);
std::string emergencyText(uint16_t code);  // the CiA 301 error code class

// ---- PDO ----
struct PdoEntry {
  uint16_t index = 0;
  uint8_t sub = 0;
  uint8_t bits = 0;  // 8, 16, 32
  uint32_t raw() const { return (uint32_t(index) << 16) | (uint32_t(sub) << 8) | bits; }
  static PdoEntry fromRaw(uint32_t raw) { return {uint16_t(raw >> 16), uint8_t(raw >> 8), uint8_t(raw)}; }
  bool operator==(const PdoEntry& o) const { return index == o.index && sub == o.sub && bits == o.bits; }
};
// Little-endian, in mapping order; values are raw (two's complement for signed objects)
CanFrame packPdo(uint32_t cob_id, const std::vector<PdoEntry>& mapping, const std::vector<uint64_t>& values);
std::vector<uint64_t> unpackPdo(const std::vector<PdoEntry>& mapping, const CanFrame& frame);
int64_t signExtend(uint64_t raw, int bits);
inline uint32_t objectKey(uint16_t index, uint8_t sub) { return (uint32_t(index) << 8) | sub; }

}  // namespace motorlab::canopen

#endif  // MOTORLAB_DRIVERS_CANOPEN_CANOPEN_H
