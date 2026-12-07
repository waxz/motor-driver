#include "drivers/canopen/canopen.h"

#include <cstdio>
#include <cstring>

namespace motorlab::canopen {

namespace {

CanFrame make(uint32_t id, uint8_t len) {
  CanFrame f;
  f.id = id;
  f.len = len;
  return f;
}

void put16(uint8_t* p, uint16_t v) { p[0] = uint8_t(v), p[1] = uint8_t(v >> 8); }
void put32(uint8_t* p, uint32_t v) {
  for (int i = 0; i < 4; ++i) p[i] = uint8_t(v >> (8 * i));
}
uint16_t get16(const uint8_t* p) { return uint16_t(p[0] | (p[1] << 8)); }
uint32_t get32(const uint8_t* p) {
  return uint32_t(p[0]) | (uint32_t(p[1]) << 8) | (uint32_t(p[2]) << 16) | (uint32_t(p[3]) << 24);
}

// SDO frame with the command byte, index and sub
CanFrame sdo(uint32_t id, uint8_t command, uint16_t index, uint8_t sub) {
  CanFrame f = make(id, 8);
  f.data[0] = command;
  put16(&f.data[1], index);
  f.data[3] = sub;
  return f;
}

}  // namespace

const char* nmtStateName(NmtState s) {
  switch (s) {
    case NmtState::BootUp: return "boot-up";
    case NmtState::Stopped: return "stopped";
    case NmtState::Operational: return "operational";
    case NmtState::PreOperational: return "pre-operational";
    case NmtState::Unknown: break;
  }
  return "unknown";
}

CanFrame nmtFrame(NmtCommand c, uint8_t node) {
  CanFrame f = make(kNmt, 2);
  f.data[0] = uint8_t(c), f.data[1] = node;
  return f;
}

CanFrame syncFrame() { return make(kSync, 0); }

CanFrame heartbeatFrame(uint8_t node, NmtState s) {
  CanFrame f = make(kHeartbeat + node, 1);
  f.data[0] = uint8_t(s);
  return f;
}

NmtState parseHeartbeat(const CanFrame& f) {
  if (f.len < 1) return NmtState::Unknown;
  switch (f.data[0] & 0x7F) {
    case 0x00: return NmtState::BootUp;
    case 0x04: return NmtState::Stopped;
    case 0x05: return NmtState::Operational;
    case 0x7F: return NmtState::PreOperational;
    default: return NmtState::Unknown;
  }
}

// ---- SDO, client side ----
CanFrame sdoUploadRequest(uint8_t node, uint16_t index, uint8_t sub) { return sdo(kSdoRx + node, 0x40, index, sub); }

CanFrame sdoUploadSegmentRequest(uint8_t node, bool toggle) {
  CanFrame f = make(kSdoRx + node, 8);
  f.data[0] = uint8_t(0x60 | (toggle ? 0x10 : 0));
  return f;
}

CanFrame sdoDownloadExpedited(uint8_t node, uint16_t index, uint8_t sub, uint32_t value, int size) {
  const int n = size < 1 ? 4 : (size > 4 ? 4 : size);
  CanFrame f = sdo(kSdoRx + node, uint8_t(0x23 | ((4 - n) << 2)), index, sub);  // ccs=1, expedited, size indicated
  put32(&f.data[4], value);
  return f;
}

CanFrame sdoAbortFrame(uint32_t cob_base, uint8_t node, uint16_t index, uint8_t sub, uint32_t code) {
  CanFrame f = sdo(cob_base + node, 0x80, index, sub);
  put32(&f.data[4], code);
  return f;
}

SdoReply parseSdoReply(const CanFrame& f) {
  SdoReply r;
  const uint8_t c = f.data[0];
  const uint8_t scs = c >> 5;
  r.index = get16(&f.data[1]);
  r.sub = f.data[3];
  if (c == 0x80) {
    r.kind = SdoReply::Abort;
    r.abort_code = get32(&f.data[4]);
  } else if (scs == 2) {  // upload initiate
    if (c & 0x02) {       // expedited
      r.kind = SdoReply::UploadExpedited;
      r.size = (c & 0x01) ? 4 - ((c >> 2) & 0x03) : 4;
      r.value = get32(&f.data[4]);
      if (r.size < 4) r.value &= (1u << (8 * r.size)) - 1;
    } else {
      r.kind = SdoReply::UploadSegmented;
      r.size = (c & 0x01) ? int(get32(&f.data[4])) : -1;
    }
  } else if (scs == 0) {  // upload segment
    r.kind = SdoReply::UploadSegment;
    r.toggle = (c & 0x10) != 0;
    r.last = (c & 0x01) != 0;
    const int n = 7 - ((c >> 1) & 0x07);
    r.data.assign(f.data.begin() + 1, f.data.begin() + 1 + n);
    r.index = 0, r.sub = 0;
  } else if (scs == 3) {
    r.kind = SdoReply::DownloadAck;
  }
  return r;
}

// ---- SDO, server side ----
SdoRequest parseSdoRequest(const CanFrame& f) {
  SdoRequest r;
  const uint8_t c = f.data[0];
  const uint8_t ccs = c >> 5;
  r.index = get16(&f.data[1]);
  r.sub = f.data[3];
  if (c == 0x80) {
    r.kind = SdoRequest::Abort;
  } else if (ccs == 2) {
    r.kind = SdoRequest::Upload;
  } else if (ccs == 3) {
    r.kind = SdoRequest::UploadSegment;
    r.toggle = (c & 0x10) != 0;
  } else if (ccs == 1) {
    if (c & 0x02) {
      r.kind = SdoRequest::DownloadExpedited;
      r.size = (c & 0x01) ? 4 - ((c >> 2) & 0x03) : 4;
      r.value = get32(&f.data[4]);
      if (r.size < 4) r.value &= (1u << (8 * r.size)) - 1;
    } else {
      r.kind = SdoRequest::DownloadSegmented;
    }
  }
  return r;
}

CanFrame sdoUploadReply(uint8_t node, uint16_t index, uint8_t sub, uint32_t value, int size) {
  const int n = size < 1 ? 4 : (size > 4 ? 4 : size);
  CanFrame f = sdo(kSdoTx + node, uint8_t(0x43 | ((4 - n) << 2)), index, sub);
  put32(&f.data[4], value);
  return f;
}

CanFrame sdoUploadSegmentedInit(uint8_t node, uint16_t index, uint8_t sub, uint32_t total) {
  CanFrame f = sdo(kSdoTx + node, 0x41, index, sub);  // scs=2, not expedited, size indicated
  put32(&f.data[4], total);
  return f;
}

CanFrame sdoUploadSegmentReply(uint8_t node, bool toggle, const uint8_t* data, int n, bool last) {
  if (n > 7) n = 7;
  CanFrame f = make(kSdoTx + node, 8);
  f.data[0] = uint8_t((toggle ? 0x10 : 0) | ((7 - n) << 1) | (last ? 1 : 0));
  std::memcpy(&f.data[1], data, size_t(n));
  return f;
}

CanFrame sdoDownloadAck(uint8_t node, uint16_t index, uint8_t sub) { return sdo(kSdoTx + node, 0x60, index, sub); }

std::string sdoAbortText(uint32_t code) {
  switch (code) {
    case ABORT_TOGGLE: return "toggle bit not alternated";
    case ABORT_TIMEOUT: return "SDO protocol timed out";
    case ABORT_COMMAND: return "command specifier not valid or unknown";
    case ABORT_UNSUPPORTED_ACCESS: return "unsupported access to an object";
    case ABORT_WRITE_ONLY: return "attempt to read a write-only object";
    case ABORT_READ_ONLY: return "attempt to write a read-only object";
    case ABORT_NO_OBJECT: return "object does not exist in the object dictionary";
    case ABORT_NOT_MAPPABLE: return "object cannot be mapped to the PDO";
    case ABORT_PDO_LENGTH: return "the mapped objects exceed the PDO length";
    case ABORT_LENGTH: return "data type does not match, length of service parameter does not match";
    case ABORT_NO_SUB: return "sub-index does not exist";
    case ABORT_VALUE_RANGE: return "value range of parameter exceeded";
    case ABORT_GENERAL: return "general error";
    case ABORT_DEVICE_STATE: return "data cannot be transferred because of the present device state";
  }
  char buf[48];
  std::snprintf(buf, sizeof buf, "abort code 0x%08X", code);
  return buf;
}

// ---- EMCY ----
Emergency parseEmergency(const CanFrame& f) {
  Emergency e;
  e.code = get16(&f.data[0]);
  e.error_register = f.data[2];
  std::memcpy(e.vendor, &f.data[3], 5);
  e.time = f.time;
  return e;
}

CanFrame emergencyFrame(uint8_t node, uint16_t code, uint8_t error_register) {
  CanFrame f = make(kEmcy + node, 8);
  put16(&f.data[0], code);
  f.data[2] = error_register;
  return f;
}

std::string emergencyText(uint16_t code) {
  if (code == 0x0000) return "error reset / no error";
  if ((code >> 8) == 0xFF) return "device specific";
  switch (code >> 12) {
    case 0x1: return "generic error";
    case 0x2: return code >= 0x2300 ? "current, device output side" : (code >= 0x2200 ? "current, inside the device" : "current");
    case 0x3: return code >= 0x3200 ? "voltage inside the device" : (code >= 0x3100 ? "mains voltage" : "voltage");
    case 0x4: return "temperature";
    case 0x5: return "device hardware";
    case 0x6: return "device software";
    case 0x7: return "additional modules";
    case 0x8: return code >= 0x8100 && code < 0x8200 ? "communication" : (code >= 0x8200 && code < 0x8300 ? "protocol error" : "monitoring");
    case 0x9: return "external error";
    case 0xF: return "additional functions";
  }
  return "unknown";
}

// ---- PDO ----
CanFrame packPdo(uint32_t cob_id, const std::vector<PdoEntry>& mapping, const std::vector<uint64_t>& values) {
  CanFrame f = make(cob_id, 0);
  int bit = 0;
  for (size_t i = 0; i < mapping.size() && i < values.size(); ++i) {
    const int bytes = mapping[i].bits / 8;
    for (int b = 0; b < bytes && bit / 8 + b < 8; ++b) f.data[bit / 8 + b] = uint8_t(values[i] >> (8 * b));
    bit += mapping[i].bits;
  }
  f.len = uint8_t(bit / 8 > 8 ? 8 : bit / 8);
  return f;
}

std::vector<uint64_t> unpackPdo(const std::vector<PdoEntry>& mapping, const CanFrame& f) {
  std::vector<uint64_t> out;
  int bit = 0;
  for (const PdoEntry& e : mapping) {
    const int bytes = e.bits / 8;
    uint64_t v = 0;
    for (int b = 0; b < bytes && bit / 8 + b < 8; ++b) v |= uint64_t(f.data[bit / 8 + b]) << (8 * b);
    out.push_back(v);
    bit += e.bits;
  }
  return out;
}

int64_t signExtend(uint64_t raw, int bits) {
  if (bits >= 64) return int64_t(raw);
  const uint64_t sign = uint64_t(1) << (bits - 1);
  raw &= (uint64_t(1) << bits) - 1;
  return int64_t((raw ^ sign) - sign);
}

}  // namespace motorlab::canopen
