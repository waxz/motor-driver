// A CAN bus in shared memory (POSIX shm): a broadcast ring of frames that several processes attach to,
// like nodes on a wire. Every participant sees every frame the others write (not its own), in order.
// Used by the "shm" adapter (the robot program's side) and motorlab_can_sim_server (the simulated
// devices' side); anything else that writes this layout can join (e.g. a Python / MuJoCo simulator).
//
// Layout (all little endian, the segment "/<name>", created by the first side with create = true):
//   Header  magic "MLCB", version 1, capacity (frames, a power of 2), slot size, head (u64, atomic:
//           frames ever written), next_participant (u32, atomic), closed (u32, atomic)
//   Slot[capacity]  seq (u64, atomic: index + 1 once published), sender (u32), pad, frame (motorlab_can_frame)
// Writers claim an index with head.fetch_add, fill the slot, then publish seq = index + 1. A reader keeps
// its own cursor (from the head when it attached); a reader more than `capacity` frames behind loses the
// oldest ones (counted as overruns).
//
// Header-only; Linux / macOS.

#ifndef MOTORLAB_DRIVERS_CAN_ADAPTERS_SHM_CAN_RING_H
#define MOTORLAB_DRIVERS_CAN_ADAPTERS_SHM_CAN_RING_H

#include "drivers/can/can_bus_plugin.h"

#include <fcntl.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <unistd.h>

#include <atomic>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <string>
#include <thread>

namespace motorlab::shm {

constexpr uint32_t kMagic = 0x42434C4D;  // "MLCB"
constexpr uint32_t kVersion = 1;

struct Header {
  uint32_t magic;
  uint32_t version;
  uint32_t capacity;
  uint32_t slot_size;
  std::atomic<uint64_t> head;
  std::atomic<uint32_t> next_participant;
  std::atomic<uint32_t> closed;
  char reserved[32];
};

struct Slot {
  std::atomic<uint64_t> seq;
  uint32_t sender;
  uint32_t pad;
  motorlab_can_frame frame;
};

static_assert(std::atomic<uint64_t>::is_always_lock_free, "lock-free 64-bit atomics needed for shared memory");

class Ring {
public:
  Ring() = default;
  Ring(const Ring&) = delete;
  Ring& operator=(const Ring&) = delete;
  ~Ring() { detach(); }

  // create: make (or reset) the segment; else open an existing one, waiting up to `wait` s for it
  bool attach(const std::string& name, bool create, uint32_t capacity, double wait, std::string& error) {
    name_ = name.empty() || name[0] != '/' ? "/" + name : name;
    capacity = roundUp(capacity < 64 ? 64 : capacity);
    const size_t bytes = sizeof(Header) + size_t(capacity) * sizeof(Slot);
    int fd = -1;
    if (create) {
      fd = ::shm_open(name_.c_str(), O_CREAT | O_RDWR, 0666);
      if (fd < 0 || ::ftruncate(fd, off_t(bytes)) != 0) return fail(error, "cannot create shared memory " + name_, fd);
    } else {
      const auto until = std::chrono::steady_clock::now() + std::chrono::duration<double>(wait);
      while ((fd = ::shm_open(name_.c_str(), O_RDWR, 0666)) < 0 && std::chrono::steady_clock::now() < until) {
        std::this_thread::sleep_for(std::chrono::milliseconds(20));
      }
      if (fd < 0) return fail(error, "no shared-memory CAN bus " + name_ + " (is the simulator running?)", fd);
    }
    struct stat st {};
    ::fstat(fd, &st);
    size_ = size_t(st.st_size);
    void* p = ::mmap(nullptr, size_, PROT_READ | PROT_WRITE, MAP_SHARED, fd, 0);
    ::close(fd);
    if (p == MAP_FAILED) return fail(error, "cannot map " + name_, -1);
    base_ = p;
    header_ = static_cast<Header*>(p);
    if (create) {
      std::memset(p, 0, size_);
      header_->capacity = capacity;
      header_->slot_size = sizeof(Slot);
      header_->version = kVersion;
      std::atomic_thread_fence(std::memory_order_release);
      header_->magic = kMagic;
      owner_ = true;
    } else {
      // wait for the creator to finish the header
      const auto until = std::chrono::steady_clock::now() + std::chrono::duration<double>(wait > 0.2 ? wait : 0.2);
      while (header_->magic != kMagic && std::chrono::steady_clock::now() < until) {
        std::this_thread::sleep_for(std::chrono::milliseconds(5));
      }
      if (header_->magic != kMagic || header_->version != kVersion || header_->slot_size != sizeof(Slot) ||
          size_ < sizeof(Header) + size_t(header_->capacity) * sizeof(Slot)) {
        detach();
        error = name_ + " is not a motorlab shared-memory CAN bus of this version";
        return false;
      }
    }
    slots_ = reinterpret_cast<Slot*>(static_cast<char*>(p) + sizeof(Header));
    mask_ = header_->capacity - 1;
    id_ = header_->next_participant.fetch_add(1) + 1;
    cursor_ = header_->head.load(std::memory_order_acquire);  // only frames from now on
    return true;
  }

  void detach() {
    if (!base_) return;
    if (owner_) {
      header_->closed.store(1);
      ::shm_unlink(name_.c_str());
    }
    ::munmap(base_, size_);
    base_ = nullptr, header_ = nullptr, slots_ = nullptr, owner_ = false;
  }

  bool attached() const { return base_ != nullptr; }
  bool closed() const { return header_ && header_->closed.load() != 0; }
  const std::string& name() const { return name_; }
  uint64_t overruns() const { return overruns_; }

  void write(const motorlab_can_frame& f) {
    const uint64_t index = header_->head.fetch_add(1, std::memory_order_acq_rel);
    Slot& s = slots_[index & mask_];
    s.seq.store(0, std::memory_order_relaxed);  // being rewritten
    s.sender = id_;
    s.frame = f;
    s.seq.store(index + 1, std::memory_order_release);
  }

  // The next frame from another participant, waiting up to `timeout` s
  bool read(motorlab_can_frame& f, double timeout) {
    const auto until = std::chrono::steady_clock::now() + std::chrono::duration<double>(timeout > 0 ? timeout : 0);
    int idle = 0;
    while (true) {
      if (next(f)) return true;
      if (std::chrono::steady_clock::now() >= until) return false;
      if (++idle < 64) std::this_thread::yield();
      else std::this_thread::sleep_for(std::chrono::microseconds(20));
    }
  }

private:
  static uint32_t roundUp(uint32_t v) {
    uint32_t p = 1;
    while (p < v) p <<= 1;
    return p;
  }
  bool fail(std::string& error, const std::string& what, int fd) {
    error = what + ": " + std::strerror(errno);
    if (fd >= 0) ::close(fd);
    return false;
  }

  bool next(motorlab_can_frame& f) {
    while (true) {
      const uint64_t head = header_->head.load(std::memory_order_acquire);
      if (cursor_ >= head) return false;
      if (head - cursor_ > header_->capacity) {  // fell behind: the oldest frames are gone
        overruns_ += head - cursor_ - header_->capacity;
        cursor_ = head - header_->capacity;
      }
      Slot& s = slots_[cursor_ & mask_];
      const uint64_t seq = s.seq.load(std::memory_order_acquire);
      if (seq != cursor_ + 1) {
        if (seq > cursor_ + 1) {  // overwritten meanwhile (a later lap)
          ++overruns_;
          ++cursor_;
          continue;
        }
        return false;  // claimed, not published yet
      }
      const uint32_t sender = s.sender;
      const motorlab_can_frame copy = s.frame;
      if (s.seq.load(std::memory_order_acquire) != cursor_ + 1) {  // overwritten while copying
        ++overruns_;
        ++cursor_;
        continue;
      }
      ++cursor_;
      if (sender == id_) continue;  // our own frame: a node does not receive what it sent
      f = copy;
      return true;
    }
  }

  std::string name_;
  void* base_ = nullptr;
  size_t size_ = 0;
  Header* header_ = nullptr;
  Slot* slots_ = nullptr;
  uint32_t mask_ = 0;
  uint32_t id_ = 0;
  uint64_t cursor_ = 0;
  uint64_t overruns_ = 0;
  bool owner_ = false;
};

}  // namespace motorlab::shm

#endif  // MOTORLAB_DRIVERS_CAN_ADAPTERS_SHM_CAN_RING_H
