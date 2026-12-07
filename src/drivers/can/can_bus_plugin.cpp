// Loads CAN bus adapter plugins (can_bus_plugin.h) and wraps them as CanBus.

#include "drivers/can/can_bus.h"
#include "drivers/can/can_bus_plugin.h"

#include <algorithm>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <iostream>
#include <sstream>

#ifdef _WIN32
#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#else
#include <dlfcn.h>
#include <unistd.h>
#endif

namespace motorlab {

namespace {

#ifdef _WIN32
using Library = HMODULE;
Library loadLibrary(const std::string& path, std::string& error) {
  Library h = LoadLibraryA(path.c_str());
  if (!h) error = "LoadLibrary failed (" + std::to_string(GetLastError()) + ")";
  return h;
}
void* symbol(Library h, const char* name) { return reinterpret_cast<void*>(GetProcAddress(h, name)); }
void unload(Library h) { FreeLibrary(h); }
const char kPathSep = ';';
std::filesystem::path programDir() {
  char buf[MAX_PATH];
  const DWORD n = GetModuleFileNameA(nullptr, buf, MAX_PATH);
  return std::filesystem::path(std::string(buf, n)).parent_path();
}
#else
using Library = void*;
Library loadLibrary(const std::string& path, std::string& error) {
  Library h = dlopen(path.c_str(), RTLD_NOW | RTLD_LOCAL);
  if (!h) error = dlerror();
  return h;
}
void* symbol(Library h, const char* name) { return dlsym(h, name); }
void unload(Library h) { dlclose(h); }
const char kPathSep = ':';
std::filesystem::path programDir() {
  std::error_code ec;
  const auto exe = std::filesystem::read_symlink("/proc/self/exe", ec);
  return ec ? std::filesystem::path() : exe.parent_path();
}
#endif

class PluginCanBus : public CanBus {
public:
  PluginCanBus(Library lib, motorlab_can_bus_ops ops, std::string path) : lib_(lib), ops_(ops), path_(std::move(path)) {}
  ~PluginCanBus() override {
    if (ops_.close) ops_.close(ops_.self);
    unload(lib_);
  }

  bool send(const CanFrame& f) override {
    motorlab_can_frame out{};
    out.id = f.id, out.len = f.len > 8 ? 8 : f.len, out.extended = f.extended ? 1 : 0;
    std::memcpy(out.data, f.data.data(), out.len);
    return ops_.send(ops_.self, &out) == 1;
  }

  bool receive(CanFrame& f, double timeout) override {
    motorlab_can_frame in{};
    if (ops_.receive(ops_.self, &in, timeout) != 1) return false;
    f.id = in.id, f.extended = in.extended != 0, f.len = in.len > 8 ? 8 : in.len;  // classic CAN for now
    f.data.fill(0);
    std::memcpy(f.data.data(), in.data, f.len);
    f.time = in.time;
    return true;
  }

  std::string name() const override {
    const char* n = ops_.name ? ops_.name(ops_.self) : nullptr;
    return n ? n : path_;
  }

  CanBusState state() const override {
    CanBusState s;
    if (!ops_.state) return s;
    motorlab_can_state c{};
    ops_.state(ops_.self, &c);
    s.health = (c.health >= 0 && c.health <= 4) ? CanBusState::Health(c.health) : CanBusState::Unknown;
    s.sent = c.sent, s.received = c.received, s.send_failures = c.send_failures, s.error_frames = c.error_frames;
    c.last_error[sizeof(c.last_error) - 1] = '\0';
    s.last_error = c.last_error;
    return s;
  }

private:
  Library lib_;
  motorlab_can_bus_ops ops_;
  std::string path_;
};

std::vector<std::filesystem::path> searchFolders() {
  std::vector<std::filesystem::path> dirs;
  if (const char* env = std::getenv("MOTORLAB_CAN_PLUGIN_PATH")) {
    std::stringstream ss(env);
    std::string item;
    while (std::getline(ss, item, kPathSep)) {
      if (!item.empty()) dirs.emplace_back(item);
    }
  }
  if (auto d = programDir(); !d.empty()) dirs.push_back(d);
#ifdef MOTORLAB_CAN_PLUGIN_DIR
  dirs.emplace_back(MOTORLAB_CAN_PLUGIN_DIR);
#endif
  std::vector<std::filesystem::path> unique;
  for (const auto& d : dirs) {
    std::error_code ec;
    const auto canonical = std::filesystem::weakly_canonical(d, ec);
    const auto& key = ec ? d : canonical;
    if (std::find(unique.begin(), unique.end(), key) == unique.end()) unique.push_back(key);
  }
  return unique;
}

}  // namespace

// The adapter library for bus `name`, or "" (the folders searched in `tried`)
std::string findCanPlugin(const std::string& name, std::vector<std::string>& tried) {
  const std::string base = "motorlab_can_" + name;
  for (const auto& dir : searchFolders()) {
    for (const std::string file : {"lib" + base + ".so", base + ".so", base + ".dll", "lib" + base + ".dylib"}) {
      const auto p = dir / file;
      std::error_code ec;
      if (std::filesystem::exists(p, ec)) return p.string();
    }
    tried.push_back(dir.string());
  }
  return {};
}

std::unique_ptr<CanBus> openPluginCanBus(const std::string& path, const nlohmann::json& config) {
  std::string error;
  Library lib = loadLibrary(path, error);
  if (!lib) {
    std::cerr << "can: cannot load the adapter " << path << ": " << error << '\n';
    return nullptr;
  }
  auto open = reinterpret_cast<motorlab_can_plugin_open_fn>(symbol(lib, MOTORLAB_CAN_PLUGIN_SYMBOL));
  if (!open) {
    std::cerr << "can: " << path << " is not a motorlab CAN adapter (no " << MOTORLAB_CAN_PLUGIN_SYMBOL << ")\n";
    unload(lib);
    return nullptr;
  }
  motorlab_can_bus_ops ops{};
  char message[512] = {0};
  const std::string text = config.dump();
  if (open(text.c_str(), &ops, message, sizeof message) != 1) {
    std::cerr << "can: " << path << ": " << (message[0] ? message : "the adapter did not open") << '\n';
    unload(lib);
    return nullptr;
  }
  if (ops.abi != MOTORLAB_CAN_PLUGIN_ABI || !ops.send || !ops.receive) {
    std::cerr << "can: " << path << ": adapter ABI " << ops.abi << ", expected " << MOTORLAB_CAN_PLUGIN_ABI << '\n';
    if (ops.close) ops.close(ops.self);
    unload(lib);
    return nullptr;
  }
  return std::make_unique<PluginCanBus>(lib, ops, path);
}

}  // namespace motorlab
