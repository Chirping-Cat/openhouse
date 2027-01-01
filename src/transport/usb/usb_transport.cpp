#include <cstdarg>
#include <array>
#include "usb_transport.hpp"
#include "common/thread_priority.hpp"
#include "hid_list.hpp"

#include <mutex>
#include "device_config.hpp"
#include "haptics.hpp"
#include "platform/platform.hpp"
#include "platform/retire_thread.hpp"

#include <hidapi/hidapi.h>

#include <algorithm>
#include <cctype>
#include <chrono>
#include <condition_variable>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <sstream>
#include <set>
#include <cstring>
#include <thread>

namespace lh::usb {

namespace {
std::string FormatLog(const char* format, va_list args) {
  // Any length: an eight-slot link line runs past 512 characters (slot 7 was cut off).
  va_list again;
  va_copy(again, args);
  const int n = std::vsnprintf(nullptr, 0, format, args);
  std::string line(size_t(std::max(n, 0)), '\0');
  if (n > 0) std::vsnprintf(line.data(), line.size() + 1, format, again);
  va_end(again);
  while (!line.empty() && line.back() == '\n') line.pop_back();
  return line;
}
}  // namespace

// A message for the sink (the session: its event log, the driver's log, the viewer).
void UsbTransport::Log(LogLevel level, const char* format, ...) {
  va_list args;
  va_start(args, format);
  auto line = FormatLog(format, args);
  va_end(args);
  // Through the decoding thread: the sink takes the session's lock, which tracking holds while it
  // works, and the reader must never wait on it. Lines stay in order with the data around them.
  decoder_.Call([level, line = std::move(line)](IInputSink* sink) { sink->OnTransportLog(level, line); });
}
namespace {

// No wireless data for this long: a new radio epoch (the receiver may have missed the off notification).
constexpr double kRadioGap = 1.0;  // s
constexpr double kSilentReopen = 5.0;  // s: a silent receiver with a device is reopened after this
// How long a receiver that doesn't say which device it has is asked again, and how often.
constexpr double kDeviceCheck = 3.0, kDeviceRecheck = 0.25;  // s

constexpr uint16_t kValveVid = 0x28de;

double HostNow() {
  using namespace std::chrono;
  return duration<double>(steady_clock::now().time_since_epoch()).count();
}

std::string Narrow(const wchar_t* w) {
  std::string s;
  if (!w) return s;
  for (; *w; ++w) s.push_back(char(*w));
  return s;
}

// Which endpoint kind a (pid, interface) pair is. Wired HMD/tracker: iface 0 = IMU,
// iface 1 = optical (verified on Index HMD 28de:2000, see ai/driver/usb_protocol.md).
bool Classify(uint16_t pid, int iface, EndpointKind& kind) {
  switch (pid) {
    // Wired receivers, as stock's device scan (bitmask 0x400040001 over 0x2000-0x2022, plus
    // 0x2300; the dongles 0x2101/0x2102 take the wireless path). Interface layout of the
    // others assumed as on 0x2000 (not yet verified on hardware).
    case 0x2000:  // Lighthouse FPGA RX (Index HMD, Vive Pro)
    case 0x2012:
    case 0x2022:
    case 0x2300:  // Bigscreen Beyond (SteamVR shows it as a Tundra device), Vive Tracker 2018/3.0
      if (iface == 0) { kind = EndpointKind::Imu; return true; }
      if (iface == 1) { kind = EndpointKind::Optical; return true; }
      // Buttons (libsurvive TRACKER0/1_BUTTONS, W_WATCHMAN1_BUTTONS): a tracker's power button
      // and pogo pins on USB. Not on 0x2000, whose iface 2 is the headset's own.
      if (iface == 2 && pid != 0x2000) { kind = EndpointKind::Buttons; return true; }
      return false;
    case 0x2101:  // Watchman dongle
    case 0x2102:  // Watchman radio / Kuroshin dongle
      if (iface == 0) { kind = EndpointKind::Wireless; return true; }
      return false;
    default:
      return false;
  }
}

}  // namespace

// ---------------------------------------------------------------- ReportDecoder

void ReportDecoder::AddEndpoint(const EndpointInfo& e) {
  auto& dev = devices_[e.serial];
  bool fresh = !dev;
  if (fresh) {
    dev = std::make_shared<DeviceState>();
    dev->id = e.serial;
  }
  if (e.vid == 0x6767) dev->clock.SetMinimumWindow(true);   // a Doorman Dongle's slot
  if (e.gyroRange >= 0) dev->gyroRange = e.gyroRange;
  if (e.accelRange >= 0) dev->accelRange = e.accelRange;
  Ep ep;
  ep.info = e;
  if (e.kind == EndpointKind::Imu) ep.imu = std::make_unique<ImuReportParser>(dev, sink_);
  if (e.kind == EndpointKind::Optical) ep.optical = std::make_unique<OpticalReportParser>(dev, sink_);
  if (e.kind == EndpointKind::Wireless) ep.wireless = std::make_unique<WirelessReportParser>(dev, sink_);
  if (e.kind == EndpointKind::Buttons) ep.buttons = std::make_unique<ButtonsReportParser>(dev, sink_);
  eps_[e.ep] = std::move(ep);
  // The buttons interface carries no config: its device attaches with its IMU interface.
  // Announced when it's new, carries a config, or is the device's only endpoint again after
  // an unplug (a replugged device without a readable config was otherwise never re-attached).
  const bool alone = std::none_of(eps_.begin(), eps_.end(), [&](const auto& other) {
    return other.first != e.ep && other.second.info.serial == e.serial;
  });
  if (e.kind != EndpointKind::Buttons && (fresh || alone || !e.configJson.empty())) sink_->OnDeviceAttached(e.serial, e.configJson);
}

void ReportDecoder::ResetWireless(Ep& ep, bool sameDevice) {
  const int optical = ep.wireless ? ep.wireless->KnownOpticalSub() : 0xff;
  const int controller = ep.wireless ? ep.wireless->KnownControllerSub() : 0xff;
  if (ep.connected) sink_->OnDeviceDetached(ep.info.serial);
  auto dev = std::make_shared<DeviceState>();
  dev->id = ep.info.serial;
  dev->gyroRange = ep.info.gyroRange;
  dev->accelRange = ep.info.accelRange;
  devices_[ep.info.serial] = dev;
  ep.wireless = std::make_unique<WirelessReportParser>(dev, sink_);
  if (ep.versioning) ep.wireless->SetPendingVersionRequest();
  if (sameDevice) ep.wireless->SeedSubProtocols(optical, controller);
  ep.connected = false;
  ep.lastWirelessReport = 0;
  ++ep.generation;
}

void ReportDecoder::OnReport(const RawReport& r) { OnReport(r.hostTime, r.ep, r.lastInBatch, r.data.data(), r.data.size()); }

void ReportDecoder::OnReport(double hostTime, uint16_t epId, bool last, const uint8_t* data, size_t len) {
  auto it = eps_.find(epId);
  if (it == eps_.end()) return;
  Ep& ep = it->second;
  if (ep.imu) ep.imu->Parse(hostTime, data, len, last);
  else if (ep.optical) ep.optical->Parse(hostTime, data, len);
  else if (ep.buttons) ep.buttons->Parse(hostTime, data, len);
  else if (ep.wireless && len) {
    if (data[0] == 0x26) { ResetWireless(ep); return; }
    if (data[0] != 0x23 && data[0] != 0x24) return;
    // Some receivers miss the off notification. A radio data gap is an epoch
    // boundary: discard protocol substate, IMU dedup timestamps and clock fit.
    if (ep.lastWirelessReport && hostTime - ep.lastWirelessReport > kRadioGap) ResetWireless(ep, true);
    if (!ep.connected) {
      sink_->OnDeviceAttached(ep.info.serial, ep.info.configJson);
      ep.connected = true;
    }
    ep.lastWirelessReport = hostTime;
    ep.wireless->Parse(hostTime, data, len, last);
  }
}

// ---------------------------------------------------------------- UsbTransport

UsbTransport::UsbTransport(IInputSink* sink, UsbTransportOptions opts)
    : sink_(sink), opts_(std::move(opts)), decoder_(sink) {
  if (opts_.steamLighthouseConfigDir.empty()) {
    opts_.steamLighthouseConfigDir = platform::SteamConfigDirectory();
  }
  if (!opts_.radioImageDir.empty()) SetRadioImageDirectory(opts_.radioImageDir);
}

UsbTransport::~UsbTransport() { Stop(); }

std::string UsbTransport::LoadSteamConfig(const std::string& dir, const std::string& serial) {
  std::string lower = serial;
  std::transform(lower.begin(), lower.end(), lower.begin(), [](unsigned char c) { return std::tolower(c); });
  std::ifstream f(platform::FsPath(dir + "/" + lower + "/config.json"));
  if (!f) return {};
  std::stringstream ss;
  ss << f.rdbuf();
  return ss.str();
}

bool UsbTransport::FetchRangeModes(hid_device_* dev, int8_t& gyro, int8_t& accel, std::stop_token stop) {
  // 0x3ce260: feature report 0x01 -> [id][gyroRange][accelRange]
  for (int attempt = 0; attempt < 100 && !stop.stop_requested(); ++attempt) {
    unsigned char buf[65] = {0x01};
    const int n = hid_get_feature_report(dev, buf, sizeof buf);
    if (n >= 3 && buf[0] == 0x01 && buf[1] < 4 && buf[2] < 4) {
      gyro = int8_t(buf[1]); accel = int8_t(buf[2]); return true;
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(1));
  }
  return false;
}

std::optional<uint32_t> UsbTransport::ConnectedSerial(hid_device_* receiver) {
  DeviceInfo di;
  if (!QueryDeviceInfo(receiver, &di, 2)) return std::nullopt;
  return di.serial;
}

// Whether the device on a receiver is no longer the one it was set up for. A dongle can be
// paired with several devices and serves whichever is on (one at a time), staying plugged in; it was
// identified only when opened, so a 3.0 tracker switched on in place of a 2018 one was taken for it,
// with the 2018's sensor layout. Asked only after a disconnect or a radio gap (Run asks again while
// the receiver doesn't answer). Runs on the probe thread, on a second handle to the receiver: the
// reader thread's handle stays its own. 1: another device, 0: the same one, -1: no answer.
int UsbTransport::OtherDeviceConnected(const std::string& path, const std::string& serial, const std::string& receiver) {
  hid_device* h = nullptr;
  {
    static std::mutex openMutex;  // hid_open_path's error string is process-wide
    std::lock_guard openLock(openMutex);
    h = hid_open_path(path.c_str());
  }
  if (!h) return -1;
  DeviceInfo di;
  const bool ok = QueryDeviceInfo(h, &di, 2) && di.serial != 0;
  hid_close(h);
  if (!ok) return -1;
  char sn[16];
  snprintf(sn, sizeof sn, "LHR-%08X", di.serial);
  if (serial == sn) return 0;
  Log(LogLevel::Info, "%s: receiver %s now has %s; reopening it to set that device up\n", serial.c_str(), receiver.c_str(), sn);
  return 1;
}

void UsbTransport::RunDeviceChecks() {
  std::vector<std::shared_ptr<DeviceCheck>> checks;
  {
    std::lock_guard lock(hapticMutex_);
    checks = deviceChecks_;
  }
  for (auto& c : checks) {
    if (stop_) return;
    const int result = OtherDeviceConnected(c->path, c->serial, c->receiver);
    std::lock_guard lock(hapticMutex_);
    c->result = result;
    std::erase(deviceChecks_, c);
  }
}

bool UsbTransport::QueryDeviceInfo(hid_device_* dev, DeviceInfo* info, int attempts, std::stop_token stop) {
  // 0x3dd8a0: feature 0xff [0x83] then read back a TLV list of 5-byte entries
  // {u8 type; u32 value}; type 2 bit 3 = wireless protocol versioning supported.
  unsigned char req[64] = {0xff, 0x83};
  unsigned char buf[64];
  int n = -1;
  for (int attempt = 0; attempt < attempts && !stop.stop_requested(); attempt++) {
    if (hid_send_feature_report(dev, req, sizeof req) < 0) {
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
      continue;
    }
    for (int k = 0; k < 10 && !stop.stop_requested(); k++) {
      std::memset(buf, 0, sizeof buf);
      buf[0] = 0xff;
      n = hid_get_feature_report(dev, buf, sizeof buf);
      if (n >= 3 && buf[1] == 0x83 && buf[2] != 0) break;
      std::this_thread::sleep_for(std::chrono::milliseconds(5));
    }
    if (n >= 3 && buf[1] == 0x83 && buf[2] != 0) break;
  }
  if (n < 3 || buf[1] != 0x83) return false;
  const int count = buf[2] / 5;
  for (int i = 0; i < count && 3 + 5 * i + 5 <= n; i++) {
    const unsigned char* e = buf + 3 + 5 * i;
    const uint32_t v = uint32_t(e[1]) | uint32_t(e[2]) << 8 | uint32_t(e[3]) << 16 | uint32_t(e[4]) << 24;
    if (e[0] == 0) info->serial = v;                       // radio-side device serial
    if (e[0] == 2) info->supportsVersioning = (v >> 3) & 1;
  }
  return true;
}

bool UsbTransport::RequestProtocolVersion(hid_device_* dev, int version) {
  // 0x3cc9a0: feature 0xff [0x87, 0x03, 0x00, u16 version]
  unsigned char req[64] = {0xff, 0x87, 0x03, 0x00, uint8_t(version), uint8_t(version >> 8)};
  return hid_send_feature_report(dev, req, sizeof req) >= 0;
}

// An OS call can outlive even the driver instance. Share only the settings and config cache
// for this run. In particular, don't copy the sink or the callbacks from UsbTransportOptions.
struct UsbTransport::OpenSession {
  explicit OpenSession(const UsbTransportOptions& opts)
      : configDir(opts.steamLighthouseConfigDir), fetchConfig(opts.fetchConfigIfMissing), saveConfig(opts.saveSteamConfig) {}
  const std::string configDir;
  const bool fetchConfig, saveConfig;
  std::stop_source stop;
  std::mutex mutex;
  std::condition_variable_any changed;
  std::map<std::string, std::string> configs;  // serial -> JSON, reused on reconnect
};

struct UsbTransport::OpenTask {
  explicit OpenTask(std::shared_ptr<OpenSession> run, HidEntry device = {})
      : session(std::move(run)), stop(session->stop.get_token()), entry(std::move(device)) {}
  std::shared_ptr<OpenSession> session;
  std::stop_token stop;
  const HidEntry entry;
  // Until taken by the probe or startup thread the task owns the handle, even after Stop.
  std::unique_ptr<hid_device, decltype(&hid_close)> handle{nullptr, hid_close};
  Open endpoint;
  OpenResult result = OpenResult::Failed;
  bool done = false;  // under session->mutex
  std::vector<std::pair<LogLevel, std::string>> logs;

  OpenResult OpenEndpoint();
  void CompleteSetup(Open& o, bool supportsVersioning);
#if defined(__GNUC__) || defined(__clang__)
  __attribute__((format(printf, 3, 4)))
#endif
  void Log(LogLevel level, const char* format, ...) {
    va_list args;
    va_start(args, format);
    logs.emplace_back(level, FormatLog(format, args));
    va_end(args);
  }
  void FlushLogs(UsbTransport& transport) {
    for (const auto& [level, line] : logs) transport.Log(level, "%s", line.c_str());
  }
};

bool UsbTransport::Opening::Done() const {
  std::lock_guard lock(task->session->mutex);
  return task->done;
}

void UsbTransport::BeginOpens() {
  openSession_ = std::make_shared<OpenSession>(opts_);
  nextEp_ = 0;
  stop_ = false;
}

UsbTransport::OpenResult UsbTransport::OpenTask::OpenEndpoint() {
  Open& o = endpoint;
  o.path = entry.path;
  o.info.serial = Narrow(entry.serial.c_str());
  // hid_open_path replaces a process-wide error string. Serialise just the open, and let
  // cancelled attempts leave the queue even if the call ahead of them never returns.
  static std::timed_mutex openMutex;
  {
    std::unique_lock lock(openMutex, std::defer_lock);
    while (!lock.try_lock_for(std::chrono::milliseconds(50)))
      if (stop.stop_requested()) return OpenResult::Failed;
    if (stop.stop_requested()) return OpenResult::Failed;
    handle.reset(hid_open_path(entry.path.c_str()));
  }
  if (!handle || stop.stop_requested()) return OpenResult::Failed;
  o.dev = handle.get();
  hid_set_nonblocking(o.dev, 1);
  EndpointKind kind{};
  Classify(entry.pid, entry.iface, kind);
  o.port = entry.port;
  o.info.vid = entry.vid;
  o.info.pid = entry.pid;
  o.info.iface = uint8_t(entry.iface);
  o.info.kind = kind;
  const double t0 = HostNow();
  DeviceInfo di;
  // Short query: a receiver without a device keeps answering "nothing yet".
  const bool haveInfo = kind == EndpointKind::Wireless && QueryDeviceInfo(o.dev, &di, 1, stop);
  if (stop.stop_requested()) return OpenResult::Failed;
  Log(LogLevel::Debug, "%s pid %04x iface %d: device info %s serial %08X in %.0f ms\n", o.info.serial.c_str(), o.info.pid,
            o.info.iface, haveInfo ? "ok" : "failed", di.serial, (HostNow() - t0) * 1000);
  if (kind == EndpointKind::Wireless && (!haveInfo || di.serial == 0)) {
    // No device on this receiver (yet): reading its range modes and config would
    // only time out (~1.5 s each). The probe thread picks the device up later,
    // like the stock driver's "Connected to receiver".
    o.receiver = o.info.serial;
    return OpenResult::Idle;
  }
  if (haveInfo && di.serial != 0) {
    char sn[16];
    snprintf(sn, sizeof sn, "LHR-%08X", di.serial);
    o.receiver = o.info.serial;
    o.info.serial = sn;  // device id = tracked device serial, not the dongle's
  }
  CompleteSetup(o, haveInfo && di.supportsVersioning);
  Log(LogLevel::Debug, "%s set up in %.0f ms\n", o.info.serial.c_str(), (HostNow() - t0) * 1000);
  return OpenResult::Ready;
}

void UsbTransport::Enumerate(bool startup) {
  static const bool ohOnly = getenv("LH_DOORMAN_ONLY") != nullptr;  // only the Doorman Dongle (testing)
  if (ohOnly) return;
  Enumerate(startup, ListHid(kValveVid), kOpenDeadlineMs);
}

void UsbTransport::Enumerate(bool startup, const std::vector<HidEntry>& list, int deadlineMs) {
  std::set<std::string> present;
  const size_t first = opening_.size();
  for (const HidEntry& d : list) {
    if (stop_) break;
    EndpointKind kind;
    if (!Classify(d.pid, d.iface, kind)) continue;
    present.insert(d.path);
    {
      // One reservation from launch through adoption. A rescan can't race a late completion.
      std::lock_guard lock(pathsMutex_);
      if (!paths_.insert(d.path).second) continue;
    }
    auto task = std::make_shared<OpenTask>(openSession_, d);
    opening_.push_back({task, {}});
    try {
      opening_.back().worker = std::thread([task] {
        task->result = task->OpenEndpoint();
        {
          std::lock_guard lock(task->session->mutex);
          task->done = true;
        }
        task->session->changed.notify_all();
      });
    } catch (const std::system_error& error) {
      opening_.pop_back();
      {
        std::lock_guard lock(pathsMutex_);
        paths_.erase(d.path);
      }
      if (failedPaths_.insert(d.path).second)
        Log(LogLevel::Warn, "cannot start open for %s: %s\n", d.path.c_str(), error.what());
    }
  }
  // Each device reads its config in parallel. Only the new opens share this scan's budget.
  if (opening_.size() > first) {
    std::unique_lock lock(openSession_->mutex);
    openSession_->changed.wait_for(lock, openSession_->stop.get_token(), std::chrono::milliseconds(deadlineMs), [&] {
      for (size_t i = first; i < opening_.size(); ++i)
        if (!opening_[i].task->done) return false;
      return true;
    });
  }
  TakeOpens(startup);
  if (startup || stop_) return;
  // A receiver unplugged while it had no device: nothing reads it, so notice here.
  for (size_t i = 0; i < idle_.size();) {
    if (present.count(idle_[i].path)) { ++i; continue; }
    Log(LogLevel::Info, "receiver %s unplugged\n", idle_[i].receiver.c_str());
    DropReceiver(idle_[i].receiver);
    hid_close(idle_[i].dev);
    {
      std::lock_guard lock(pathsMutex_);
      paths_.erase(idle_[i].path);
    }
    idle_.erase(idle_.begin() + long(i));
  }
}

void UsbTransport::TakeOpens(bool startup) {
  for (auto& opening : opening_) {
    if (stop_) break;
    auto& task = *opening.task;
    if (!opening.Done()) {
      if (!opening.late) {
        opening.late = true;
        Log(LogLevel::Warn, "%s (%s) isn't answering; going on without it. If it stays that way, unplug it and plug it back in\n",
            Narrow(task.entry.serial.c_str()).c_str(), task.entry.path.c_str());
      }
      continue;
    }
    opening.worker.join();
    Open& o = task.endpoint;
    if (task.result == OpenResult::Failed) {
      {
        std::lock_guard lock(pathsMutex_);
        paths_.erase(o.path);
      }
      if (failedPaths_.insert(o.path).second) Log(LogLevel::Warn, "cannot open %s\n", o.path.c_str());
      if (opening.late) Log(LogLevel::Info, "%s answered, but couldn't be opened; trying again\n", o.info.serial.c_str());
      continue;
    }
    failedPaths_.erase(o.path);
    task.FlushLogs(*this);
    if (opening.late) Log(LogLevel::Info, "%s: answering now (%s)\n", o.info.serial.c_str(), o.path.c_str());
    else if (!startup) Log(LogLevel::Info, "%s: plugged in (%s)\n", o.info.serial.c_str(), o.path.c_str());
    const bool idle = task.result == OpenResult::Idle;
    if (o.info.kind == EndpointKind::Wireless) SetReceiver(o, idle ? "" : o.info.serial);
    if (idle) {
      idle_.push_back(std::move(o));
    } else {
      o.info.ep = nextEp_++;
      if (startup) {
        capture_.WriteEndpoint(o.info);
        decoder_.AddEndpoint(o.info);
        if (o.info.kind == EndpointKind::Imu && o.receiver.empty()) doormanCarriers_.AddWired(o.info.serial);
        open_.push_back(std::make_shared<Active>(std::move(o)));
      } else {
        std::lock_guard lock(pendingMutex_);
        pending_.push_back(std::move(o));
        havePending_ = true;
      }
    }
    task.handle.release();  // now in a list that Stop closes
  }
  std::erase_if(opening_, [](const Opening& o) { return !o.worker.joinable(); });
}

void UsbTransport::SetCapture(const std::string& path) {
  std::lock_guard lock(captureMutex_);
  captureRequest_ = path;
  haveCaptureRequest_ = true;
}

bool UsbTransport::FinishCapture(double timeout) {
  const auto until = std::chrono::steady_clock::now() + std::chrono::duration<double>(timeout);
  while (true) {
    {
      std::lock_guard lock(captureMutex_);
      if (!haveCaptureRequest_) break;
    }
    if (std::chrono::steady_clock::now() > until) return false;
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  capture_.Drain();
  return true;
}

bool UsbTransport::Start() {
  if (thread_.joinable() || !open_.empty()) return false;
  decoder_.Reset();  // no stale unwrap/protocol state after Stop/Start
  decoder_.Start();
  if (hid_init() != 0) return false;
  if (!opts_.capturePath.empty() && !capture_.Open(opts_.capturePath)) {
    Log(LogLevel::Error, "cannot open capture %s\n", opts_.capturePath.c_str());
    return false;
  }
  capture_.SetRecent(opts_.recentCapture ? 60 : 0, 6);  // 5-6 minutes
  BeginOpens();
  {
    // Steam's watchdog (this driver, loaded in Steam) may be mid-query on a dongle: two
    // processes' device-info requests at once wedge it, and the next HID read here then
    // hangs until SteamVR aborts the driver. Its poll is short; it then sees vrserver and stops.
    lh::platform::DongleQueryLock lock;
    if (!lock.Acquire(std::chrono::seconds(3))) Log(LogLevel::Warn, "Steam's watchdog still busy with the dongles; going ahead\n");
    Enumerate(true);
  }
  // Interfaces that exist but can't be opened are held by someone else (SteamVR):
  // fail. With none plugged in at all, run and wait for one (hotplug).
  if (open_.empty() && idle_.empty() && !failedPaths_.empty()) {
    Stop();  // another attempt may still be blocked when the caller retries Start
    return false;
  }
  if (open_.empty() && idle_.empty()) Log(LogLevel::Info, "no Lighthouse receivers yet; waiting for one to be plugged in\n");
  StartReader();
  probe_ = std::thread(&UsbTransport::ProbeMain, this);
  return true;
}

void UsbTransport::StartReader() {
  controlThread_ = std::thread(&UsbTransport::ControlMain, this);
  for (const auto& endpoint : open_)
    if (endpoint->wantVersion) RequestVersion(endpoint);
  thread_ = std::thread(&UsbTransport::Run, this);
}

bool UsbTransport::QueueControl(ControlJob job) {
  if (!controlThread_.joinable()) {   // single-pass tests, like DecodeQueue without Start()
    RunControl(job);
    return true;
  }
  {
    std::lock_guard lock(controlMutex_);
    // Preserve Haptic/PowerOff coalescing across reader passes while a write is blocked.
    if (auto* next = std::get_if<HapticCommand>(&job.work); next && next->opticalMode < 0) {
      for (auto it = controls_.begin(); it != controls_.end();) {
        const auto* old = std::get_if<HapticCommand>(&it->work);
        if (!old || old->serial != next->serial) { ++it; continue; }
        if (old->powerOff && !next->powerOff) return true;
        if (next->powerOff || old->opticalMode < 0) it = controls_.erase(it);
        else ++it;
      }
    }
    if (stop_ || controls_.size() >= kMaxCommands) return false;
    controls_.push_back(std::move(job));
  }
  controlCv_.notify_one();
  return true;
}

void UsbTransport::ControlMain() {
  for (;;) {
    ControlJob job;
    {
      std::unique_lock lock(controlMutex_);
      controlCv_.wait(lock, [this] { return stop_ || !controls_.empty(); });
      if (stop_) return;
      job = std::move(controls_.front());
      controls_.pop_front();
    }
    std::unique_lock<std::mutex> io;
    if (job.endpoint) io = std::unique_lock(job.endpoint->io);
    if (stop_) return;
    RunControl(job);
  }
}

void UsbTransport::RunControl(const ControlJob& job) {
  // An unplug or successful pairing retires this particular open, even if the
  // same path or serial is already back on a new handle.
  if (const auto* command = std::get_if<HapticCommand>(&job.work)) {
    SendCommand(*command, job.endpoint);
  } else if (!job.endpoint->disconnected && !job.endpoint->paired) {
    std::get<ReceiverWork>(job.work)(*job.endpoint);
  }
}

namespace {
// 0x3cd640/0x3e0d90: the sensor type is the low byte of the "hardware id" u32 in
// the firmware version report (feature 0x05; byte 41 with the report id at [0]).
// Receivers relay the request over the radio, so early reads fail; stock retries
// up to 100 times. Valid when the build timestamp at [1..4] and the id are
// non-zero and the type is <= 11. Returns -1 otherwise.
int ReadSensorType(hid_device* dev, std::stop_token stop) {
  for (int attempt = 0; attempt < 100 && !stop.stop_requested(); ++attempt) {
    unsigned char b[65] = {0x05};
    const int n = hid_get_feature_report(dev, b, sizeof b);
    if (n >= 45) {
      uint32_t build = 0, hwid = 0;
      std::memcpy(&build, b + 1, 4);
      std::memcpy(&hwid, b + 41, 4);
      if (!build || !hwid || (hwid & 0xff) > 11) return -1;
      return int(hwid & 0xff);
    }
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }
  return -1;
}

// Records the hardware sensor type in the device JSON (TrackedObjectModel reads
// "sensor_type"); captures keep it with the endpoint config.
void AddSensorType(std::string* json, int type) {
  const size_t brace = json->find('{');
  if (brace == std::string::npos || json->find("\"sensor_type\"") != std::string::npos) return;
  json->insert(brace + 1, "\"sensor_type\":" + std::to_string(type) + ",");
}
}  // namespace

void UsbTransport::OpenTask::CompleteSetup(Open& o, bool supportsVersioning) {
  if (stop.stop_requested()) return;
  if (o.info.kind == EndpointKind::Buttons) return;  // input only: no sensor type, ranges or config
  if (o.info.kind != EndpointKind::Optical) {
    o.sensorType = ReadSensorType(o.dev, stop);
    Log(LogLevel::Debug, "%s: hardware sensor type %s\n", o.info.serial.c_str(),
        o.sensorType < 0 ? "unavailable (inferring from sync widths)" : std::to_string(o.sensorType).c_str());
  }
  if (o.info.kind != EndpointKind::Optical && !FetchRangeModes(o.dev, o.info.gyroRange, o.info.accelRange, stop))
    Log(LogLevel::Warn, "%s: unable to fetch gyro/accelerometer range modes\n", o.info.serial.c_str());
  // The device's own config, read once per session (as the stock driver: a config
  // rewritten with lighthouse_console takes effect on the next start); SteamVR's cached
  // copy only if the device can't be read. LH_PREFER_STEAM_CONFIG=1: the cache first.
  if (o.info.kind != EndpointKind::Optical) {
    {
      std::lock_guard lock(session->mutex);
      if (const auto it = session->configs.find(o.info.serial); it != session->configs.end()) o.info.configJson = it->second;
    }
    static const bool cacheFirst = getenv("LH_PREFER_STEAM_CONFIG") != nullptr;
    if (stop.stop_requested()) return;
    if (o.info.configJson.empty() && cacheFirst) o.info.configJson = LoadSteamConfig(session->configDir, o.info.serial);
    if (o.info.configJson.empty() && session->fetchConfig) {
      std::string error;
      const double t0 = HostNow();
      if (ReadDeviceConfig([&](uint8_t* data, size_t size) {
                             return stop.stop_requested() ? -1 : hid_get_feature_report(o.dev, data, size);
                           },
                           &o.info.configJson, &error)) {
        if (stop.stop_requested()) return;
        Log(LogLevel::Info, "%s: read device config (%lu bytes) in %.0f ms\n", o.info.serial.c_str(), (unsigned long)o.info.configJson.size(),
                (HostNow() - t0) * 1000);
        {
          std::lock_guard lock(session->mutex);
          session->configs[o.info.serial] = o.info.configJson;
        }
        // SteamVR's cache follows the device, as the stock driver keeps it: the fallbacks above, the
        // Doorman attach and the watchdog read it.
        if (session->saveConfig) {
          bool warn = false;
          const std::string note = DescribeCachedConfig(
              o.info.serial, KeepSteamConfig(session->configDir, o.info.serial, o.info.configJson), &warn);
          if (!note.empty()) Log(warn ? LogLevel::Warn : LogLevel::Info, "%s\n", note.c_str());
        }
      } else {
        Log(LogLevel::Warn, "%s: device config unavailable (%s); using SteamVR's cached copy\n", o.info.serial.c_str(), error.c_str());
      }
    }
    if (o.info.configJson.empty() && !stop.stop_requested()) o.info.configJson = LoadSteamConfig(session->configDir, o.info.serial);
  }
  if (o.sensorType >= 0 && !o.info.configJson.empty()) AddSensorType(&o.info.configJson, o.sensorType);
  o.wantVersion = supportsVersioning && (o.info.pid == 0x2101 || o.info.pid == 0x2102);
}

void UsbTransport::RequestVersion(const Endpoint& endpoint) {
  auto& o = *endpoint;
  if (o.versionWrite == VersionWrite::Queued) return;
  if (!o.versionRequestTime)
    Log(LogLevel::Debug, "%s: protocol versioning supported, requesting 1\n", o.info.serial.c_str());
  o.versionRequestTime = HostNow();  // retry even if the queue is full or the HID write fails
  o.versionWrite = VersionWrite::Queued;
  if (!QueueControl({endpoint, [this](Active& ep) {
    ep.versionWrite = VersionWrite::Idle;
    decoder_.RequestVersion(ep.info.ep);
    ep.versionRequestTime = HostNow();
    RequestProtocolVersion(ep.dev, 1);
  }})) o.versionWrite = VersionWrite::Deferred;
}

void UsbTransport::WakeDarkDevice(const Endpoint& endpoint, double now) {
  auto& o = *endpoint;
  constexpr double kFirst = 3.0, kMax = 60.0;  // s without light
  if (!o.wantVersion || o.info.kind != EndpointKind::Wireless) return;
  const auto w = decoder_.State(o.info.ep);
  if (!w.wireless) return;
  if (o.lightAt == 0) o.lightAt = o.imuAt = now;
  if (w.lightPackets != o.lightPackets) {
    o.lightPackets = w.lightPackets;
    o.lightAt = now;
    o.wakes = 0;
  }
  if (w.imuPackets != o.imuPackets) {
    o.imuPackets = w.imuPackets;
    o.imuAt = now;
  }
  if (o.versionRequestTime != 0 || w.protocolVersion == 2) return;   // a request is on its way
  const double wait = std::min(kMax, kFirst * double(1u << std::min(o.wakes, 5)));
  const double dark = now - o.lightAt;
  if (dark < wait || now - o.imuAt > 0.5 || now - o.lastWake < wait) return;
  // Taking turns: its protocol requested again, then its light mode cycled (the other mode, and
  // back to the one it announced), in case the request alone doesn't bring the light back.
  const int mode = w.opticalSub;
  const bool cycle = (o.wakes & 1) && (mode == 0 || mode == 1);
  Log(o.wakes == 0 ? LogLevel::Info : LogLevel::Debug, "%s: no light for %.0f s while its IMU keeps coming; %s\n",
      o.info.serial.c_str(), dark, cycle ? "cycling its light mode" : "asking for its radio protocol again");
  o.lastWake = now;
  ++o.wakes;
  if (!cycle) {
    RequestVersion(endpoint);
    return;
  }
  std::lock_guard lock(hapticMutex_);
  if (haptics_.size() + 2 > kMaxCommands) return;
  haptics_.push_back({o.info.serial, OpticalSubProtocolReport(1 - mode), now + 1.0, false, 1 - mode});
  haptics_.push_back({o.info.serial, OpticalSubProtocolReport(mode), now + 1.0, false, mode});
}

void UsbTransport::SetReceiver(const Open& o, const std::string& connected) {
  std::lock_guard lock(receiversMutex_);
  Receiver r{o.receiver, connected, o.info.pid};
  r.port = o.port;
  receivers_[o.receiver] = r;
}

void UsbTransport::DropReceiver(const std::string& serial) {
  std::lock_guard lock(receiversMutex_);
  receivers_.erase(serial);
}

std::vector<UsbTransport::Receiver> UsbTransport::Receivers() const {
  std::vector<Receiver> out;
  {
    std::lock_guard lock(receiversMutex_);
    for (const auto& [serial, r] : receivers_) out.push_back(r);
  }
  // Each slot of a Doorman Dongle shows as a receiver of its own, empty ones too, so SteamVR's
  // pairing page sees what's free: empty slots first (pairing takes the first one offered free),
  // then paired ones, whose device may be off (pairing into one of those replaces it). With
  // several dongles, every dongle's empty slots come before any paired one, each by dongle serial. The empty slots of
  // a dongle in use as a repeater come after the others': pairing there ends its relaying.
  std::vector<Receiver> slots;
  std::set<std::string> repeating;
  for (const auto& dongle : DoormanDongles()) {
    const bool repeater = dongle->Repeater().role == 1;
    for (const auto& st : dongle->SlotStats()) {   // none while the dongle isn't open
      Receiver r;
      r.serial = dongle->Serial() + "/" + std::to_string(st.slot);
      r.connected = st.serial; r.pid = 0x0001; r.kind = "openhouse"; r.slot = st.slot;
      r.linked = st.active; r.kBytesPerSec = st.kBytesPerSec; r.framesPerSec = st.framesPerSec;
      r.lossPercent = st.lossPercent; r.dropsPerSec = st.dropsPerSec;
      r.rssiDongle = st.rssiDongle; r.rssiDevice = st.rssiDevice; r.devicesOnDongle = st.devicesOnDongle;
      r.paired = st.used; r.off = st.off;
      r.name = st.name; r.keepsName = st.haveName;
      r.firmware = st.dongleFirmware; r.radio = st.radio; r.firmwareOld = st.dongleOld; r.radioOld = st.radioOld;
      r.viaRepeaterPerSec = st.viaRepeaterPerSec; r.viaRepeaterPercent = st.viaRepeaterPercent;
      r.lossAlonePercent = st.lossAlonePercent;
      r.radioIncompatible = st.radioIncompatible; r.repairs = st.repairs;
      r.update = RadioUpdateStateName(st.update);
      r.updateProgress = st.updateProgress;
      r.updateError = st.updateError;
      r.diag = st.diag;
      if (repeater) repeating.insert(r.serial);
      slots.push_back(r);
    }
  }
  const auto order = [&](const Receiver& r) { return r.paired ? 2 : repeating.count(r.serial) ? 1 : 0; };
  std::stable_sort(slots.begin(), slots.end(), [&](const auto& a, const auto& b) { return order(a) < order(b); });
  out.insert(out.end(), slots.begin(), slots.end());
  return out;
}

std::vector<DoormanRepeaterStatus> UsbTransport::DoormanRepeaters() const {
  std::vector<DoormanRepeaterStatus> out;
  for (const auto& dongle : DoormanDongles()) {
    auto rep = dongle->Repeater();
    if (rep.role < 0) continue;
    rep.serial = dongle->Serial();
    out.push_back(std::move(rep));
  }
  for (auto& rep : out)   // each repeater's main, if it's plugged in here too
    for (const auto& m : out)
      if (rep.role == 1 && m.role == 0 && m.netBase == rep.mainBase) rep.mainSerial = m.serial;
  return out;
}

void UsbTransport::OnDeviceGone(const DeviceId& serial) {
  {
    std::lock_guard lock(receiversMutex_);
    for (auto& [id, r] : receivers_) {
      if (r.connected == serial) r.connected.clear();
    }
  }
  for (const auto& dongle : DoormanDongles()) dongle->DeviceGone(serial);
}

std::vector<std::shared_ptr<DoormanDongle>> UsbTransport::DoormanDongles() const {
  std::lock_guard lock(doormanMutex_);
  return doorman_;
}

void UsbTransport::ScanDoorman() {
  std::map<std::string, int> shared;
  auto found = ScanDoormanDongles(&shared);
  for (const auto& [serial, count] : shared)
    if (doormanShared_.insert(serial).second)
      Log(LogLevel::Warn, "%d Doorman Dongles share the name %s (the same USB serial): their interfaces can't be told "
                          "apart, so none of them is used\n", count, serial.c_str());
  std::erase_if(doormanShared_, [&](const std::string& serial) { return !shared.count(serial); });
  std::lock_guard lock(doormanMutex_);
  doormanFound_ = std::move(found);
}

void UsbTransport::PumpDoorman(double now) {
  std::optional<std::vector<DoormanDongleFound>> found;
  std::vector<std::shared_ptr<DoormanDongle>> dongles;
  std::map<std::string, Hold> holds;
  {
    std::lock_guard lock(doormanMutex_);
    found.swap(doormanFound_);
    dongles = doorman_;
    holds.swap(doormanHoldReq_);
  }
  const auto findDongle = [&](const std::string& serial) {
    return std::find_if(dongles.begin(), dongles.end(), [&](const auto& d) { return d->Serial() == serial; });
  };
  for (auto& [serial, request] : holds) {
    auto old = doormanHeld_.extract(serial);
    if (old) old.mapped().Reply(false);
    if (request.seconds <= 0) {
      request.Reply(true);
      continue;
    }
    request.seconds = now + std::min(request.seconds, 600.0);
    if (auto it = findDongle(serial); it != dongles.end() && !(*it)->BeginHandover()) {
      request.Reply(false);
      continue;
    }
    doormanHeld_.emplace(serial, std::move(request));
  }
  for (auto it = doormanHeld_.begin(); it != doormanHeld_.end();) {
    auto& [serial, hold] = *it;
    if (now >= hold.seconds) {
      hold.Reply(false);
      it = doormanHeld_.erase(it);
      continue;
    }
    auto d = findDongle(serial);
    if (d == dongles.end() || !(*d)->HandoverPending()) hold.Reply(true);
    ++it;
  }
  const auto held = [&](const std::string& serial) { return doormanHeld_.count(serial) != 0; };
  if (found) {
    for (const auto& f : *found) {
      auto it = findDongle(f.serial);
      if (it == dongles.end()) {
        auto dongle = std::make_shared<DoormanDongle>(
            f.serial, sink_, &decoder_, &capture_, &nextEp_, opts_.steamLighthouseConfigDir,
            [this](LogLevel level, const std::string& text) { Log(level, "%s\n", text.c_str()); }, &doormanCarriers_);
        dongle->SetAutoRadioUpdate(opts_.autoRadioUpdate);
        dongle->SetSaveSteamConfig(opts_.saveSteamConfig);
        const auto bySerial = [](const auto& a, const auto& b) { return a->Serial() < b->Serial(); };
        dongles.insert(std::upper_bound(dongles.begin(), dongles.end(), dongle, bySerial), dongle);
        std::lock_guard lock(doormanMutex_);
        doorman_ = dongles;
        it = std::find(dongles.begin(), dongles.end(), dongle);
      }
      DoormanDongle& dongle = **it;
      if (!dongle.IsOpen() && !held(f.serial)) dongle.Open(f, now);
    }
  }
  PlanDoormanHomes(dongles, now);
  // No lock held: a device detaching here calls back into OnDeviceGone through the sink.
  for (const auto& dongle : dongles)
    if (!held(dongle->Serial())) dongle->Pump(now);
}

void UsbTransport::HoldDoormanDongle(const std::string& serial, double seconds, std::function<void(bool)> done) {
  Hold request{seconds, std::move(done)};
  {
    std::lock_guard lock(doormanMutex_);
    std::swap(doormanHoldReq_[serial], request);
  }
  request.Reply(false);   // a superseded request, outside the lock
}

void UsbTransport::SetDoormanChannelPolicy(const DoormanChannelPolicy& policy) {
  std::lock_guard lock(channelPolicyMutex_);
  if (policy == channelPolicy_) return;
  channelPolicy_ = policy;
  channelPolicyDirty_ = true;
}

void UsbTransport::PlanDoormanHomes(const std::vector<std::shared_ptr<DoormanDongle>>& dongles, double now) {
  {
    std::lock_guard lock(channelPolicyMutex_);
    if (channelPolicyDirty_) {
      homePlanner_.SetPolicy(channelPolicy_);
      channelPolicyDirty_ = false;
    }
  }
  const DoormanChannelPolicy& policy = homePlanner_.Policy();
  // An idle dongle (no devices connected) sends nothing but join beacons (outside every home),
  // so it doesn't claim a slice of the multi-dongle split; it still obeys its own user policy so
  // configured blacklists/whitelists take effect immediately when the first device joins.
  auto idleHomeFor = [&](const std::string& serial) -> uint16_t {
    const auto it = policy.dongles.find(serial);
    if (it != policy.dongles.end()) {
      if (it->second.mode == DoormanChannelPolicy::Mode::Whitelist && DoormanPopcount(it->second.mask) >= homePlanner_.MinHome())
        return it->second.mask;
      if (it->second.mode == DoormanChannelPolicy::Mode::Blacklist) {
        const uint16_t m = uint16_t(0xFFFFu & ~it->second.mask);
        if (DoormanPopcount(m) >= homePlanner_.MinHome()) return m;
      }
    }
    const uint16_t g = uint16_t(0xFFFFu & ~policy.globalBlacklist);
    return DoormanPopcount(g) >= homePlanner_.MinHome() ? g : uint16_t(0xFFFF);
  };
  std::vector<DoormanDongle*> open;   // in serial order (doorman_ is kept sorted): the same split every time
  std::vector<std::string> serials;
  for (const auto& d : dongles) {
    if (!d->IsOpen()) continue;
    if (d->Repeater().role != 1) d->SetHopTuning(policy.tuning);
    if (d->Connected().empty()) {
      d->SetHome(idleHomeFor(d->Serial()));
      d->WatchChannels(false);
      continue;
    }
    open.push_back(d.get());
    serials.push_back(d->Serial());
  }
  for (DoormanDongle* d : open) {
    // Poll cmd 0x27 for single dongles too so 30 s logs record active masks and per-channel loss.
    d->WatchChannels(true);
    DoormanDongle::ChannelReport report;
    if (d->TakeChannels(&report)) homePlanner_.Observe(d->Serial(), report.mask, report.loss, now);
  }
  // Each dongle here gets channels of its own at once. Ones that can share them out over the air do so only when a
  // dongle of another PC is there too (firmware: home_split). Left to share from the start, dongles that kept losing
  // step never agreed and all of them hopped on all 16 (upstream issue 330).
  const bool shared = DoormanChannelsAutomatic(policy) &&
                      std::all_of(open.begin(), open.end(), [](const DoormanDongle* d) { return d->SharesChannels(); });
  const std::vector<uint16_t> homes = homePlanner_.Homes(serials, now);
  const int own = shared ? std::min(int(open.size()), homePlanner_.HomesMax()) : 0;
  if (!homePlanner_.Change().empty()) Log(LogLevel::Info, "Doorman channels: %s\n", homePlanner_.Change().c_str());
  for (size_t i = 0; i < open.size(); ++i) open[i]->SetHome(homes[i], own);
  if (int(open.size()) != homesPlannedFor_) {
    homesPlannedFor_ = int(open.size());
    if (open.size() > size_t(homePlanner_.HomesMax()))
      Log(LogLevel::Warn, "%d Doorman Dongles: more than %d share radio channels, expect more lost packets\n",
          int(open.size()), homePlanner_.HomesMax());
    else if (open.size() > 1)
      Log(LogLevel::Info, "%d Doorman Dongles: radio channels split between them\n", int(open.size()));
  }
  for (size_t i = 0; i < open.size(); ++i) {
    int channels = 0;
    for (int k = 0; k < 16; ++k) channels += (homes[i] >> k) & 1;
    const int fw = open[i]->Firmware();
    if (fw && !open[i]->TakesHome(channels) && homesOld_.insert(open[i]->Serial()).second)
      Log(LogLevel::Warn, "Doorman Dongle %s: its firmware can't take its share of the channels; update it in the openhouse installer\n",
          open[i]->Serial().c_str());
  }
}

bool UsbTransport::SetReceiverName(const std::string& receiver, const std::string& name) {
  for (const auto& dongle : DoormanDongles()) {
    const std::string& serial = dongle->Serial();
    if (receiver.size() != serial.size() + 2 || receiver.compare(0, serial.size(), serial) != 0 || receiver[serial.size()] != '/') continue;
    const char c = receiver.back();
    if (c < '0' || c >= '0' + DoormanDongle::kSlots) continue;
    return dongle->SetName(c - '0', name);
  }
  return false;
}

bool UsbTransport::StartRadioUpdate(const std::string& receiver) {
  for (const auto& dongle : DoormanDongles()) {
    const std::string& serial = dongle->Serial();
    if (receiver.size() < serial.size() + 2 || receiver.compare(0, serial.size(), serial) != 0 || receiver[serial.size()] != '/') continue;
    const std::string n = receiver.substr(serial.size() + 1);
    if (n.empty() || n.size() > 2 || !std::all_of(n.begin(), n.end(), [](char c) { return c >= '0' && c <= '9'; })) continue;
    return dongle->StartRadioUpdate(std::stoi(n));
  }
  return false;
}

bool UsbTransport::SetPairing(const std::string& receiver, int milliseconds) {
  for (const auto& dongle : DoormanDongles()) {   // the dongle ("OHDG-...") or one of its slots ("OHDG-.../3")
    const std::string& serial = dongle->Serial();
    if (receiver.compare(0, serial.size(), serial) != 0) continue;
    const std::string rest = receiver.substr(serial.size());
    const bool slotted = rest.size() == 2 && rest[0] == '/' && rest[1] >= '0' && rest[1] < '0' + DoormanDongle::kSlots;
    if (!rest.empty() && !slotted) continue;   // another dongle whose serial starts with this one's
    // One set up as a repeater takes no devices. One that became a repeater on its own is a dongle again once
    // pairing opens on it.
    if (const auto rep = dongle->Repeater(); rep.role == 1 && !rep.autoRole) return false;
    return dongle->Pair(milliseconds, slotted ? rest[1] - '0' : -1);
  }
  {
    std::lock_guard lock(receiversMutex_);
    if (!receivers_.count(receiver)) return false;
  }
  std::lock_guard lock(hapticMutex_);
  // A newer command replaces a pending one: only the last on or off counts, and a backlog
  // would reach the receiver late (an "on" after a stop, or an old "off" in a new pairing).
  std::erase_if(pairing_, [&](const PairCommand& c) { return c.receiver == receiver; });
  if (stop_ || pairing_.size() >= kMaxCommands) return false;
  pairing_.push_back({receiver, std::clamp(milliseconds, 0, 0xffff)});
  return true;
}

void UsbTransport::KeepAlive(Open& o) {
  // A VIVE Tracker 2018 didn't pair with a dongle we kept in pairing mode for over a minute,
  // and did with lighthouse_console, which sends this to a quiet dongle (as stock does).
  const auto report = ReceiverKeepaliveReport();
  const int sent = hid_send_feature_report(o.dev, report.data(), report.size()) == int(report.size()) ? 1 : 0;
  if (sent != o.keepalive)
    Log(LogLevel::Info, "receiver %s: keepalive %s\n", o.receiver.c_str(), sent ? "sent" : "failed");
  o.keepalive = sent;
}

bool UsbTransport::TakePairing(Open& o) {
  if (o.receiver.empty()) return false;
  PairCommand command;
  {
    std::lock_guard lock(hapticMutex_);
    const auto it = std::find_if(pairing_.begin(), pairing_.end(), [&](const PairCommand& c) { return c.receiver == o.receiver; });
    if (it == pairing_.end()) return false;
    command = *it;
    pairing_.erase(it);
  }
  std::array<uint8_t, 64> report{};
  report[0] = 0xff;
  report[1] = 0xad;
  report[2] = 0x03;
  report[3] = command.milliseconds > 0 ? 1 : 0;
  report[4] = uint8_t(command.milliseconds & 0xff);
  report[5] = uint8_t(command.milliseconds >> 8);
  const int n = hid_send_feature_report(o.dev, report.data(), report.size());
  Log(LogLevel::Info, "receiver %s: pairing %s (%d ms): %s\n", o.receiver.c_str(), command.milliseconds ? "on" : "off",
          command.milliseconds, n == int(report.size()) ? "sent" : "failed");
  return n == int(report.size()) && command.milliseconds > 0;
}

std::string UsbTransport::BluetoothReceiver() const {
  std::lock_guard lock(receiversMutex_);
  for (const auto& [serial, r] : receivers_)
    if (IsBluetoothReceiver(r.pid, serial)) return serial;
  return {};
}

bool UsbTransport::HasBluetoothReceiver() const { return !BluetoothReceiver().empty(); }

std::optional<RadioMode> UsbTransport::RunRadioCommand(const std::string& receiver, std::optional<RadioMode> set) {
  auto command = std::make_shared<RadioCommand>();
  command->receiver = receiver;
  command->set = set;
  auto result = command->result.get_future();
  {
    std::lock_guard lock(hapticMutex_);
    if (stop_ || radioCommands_.size() >= kMaxCommands) return std::nullopt;
    radioCommands_.push_back(command);
  }
  if (result.wait_for(std::chrono::seconds(2)) == std::future_status::ready) return result.get();
  // The receiver went away, so nothing will take it.
  std::lock_guard lock(hapticMutex_);
  radioCommands_.erase(std::remove(radioCommands_.begin(), radioCommands_.end(), command), radioCommands_.end());
  return std::nullopt;
}

void UsbTransport::TakeRadioCommands(Open& o) {
  if (o.receiver.empty()) return;
  std::vector<std::shared_ptr<RadioCommand>> commands;
  {
    std::lock_guard lock(hapticMutex_);
    for (auto it = radioCommands_.begin(); it != radioCommands_.end();) {
      if ((*it)->receiver != o.receiver) { ++it; continue; }
      commands.push_back(*it);
      it = radioCommands_.erase(it);
    }
  }
  for (const auto& command : commands) {
    std::optional<RadioMode> answer;
    if (command->set) {
      const auto report = RadioModeReport(*command->set);
      if (hid_send_feature_report(o.dev, report.data(), report.size()) == int(report.size())) {
        answer = command->set;
        o.bluetooth = *command->set == RadioMode::Bluetooth;
      }
      Log(LogLevel::Debug, "receiver %s: radio to %s: %s\n", o.receiver.c_str(),
          *command->set == RadioMode::Bluetooth ? "Bluetooth" : "Valve's", answer ? "sent" : "failed");
    } else {
      const auto query = RadioModeQuery();
      if (hid_send_feature_report(o.dev, query.data(), query.size()) == int(query.size())) {
        std::array<uint8_t, 64> reply{};
        reply[0] = 0xff;
        const int n = hid_get_feature_report(o.dev, reply.data(), reply.size());
        answer = ParseRadioMode(reply.data(), n);
      }
    }
    command->result.set_value(answer);
  }
}

bool UsbTransport::SetBluetoothRadio(bool on) {
  const std::string receiver = BluetoothReceiver();
  if (receiver.empty()) return false;
  if (!on) return RunRadioCommand(receiver, RadioMode::Valve).has_value();
  bool ok = false;
  if (RunRadioCommand(receiver, RadioMode::Bluetooth)) {
    for (int attempt = 0; attempt < 3 && !ok; ++attempt) {
      if (attempt) std::this_thread::sleep_for(std::chrono::milliseconds(10));
      ok = RunRadioCommand(receiver, std::nullopt) == RadioMode::Bluetooth;
    }
  }
  if (!ok) {
    Log(LogLevel::Warn, "receiver %s: its radio didn't switch to Bluetooth\n", receiver.c_str());
    RunRadioCommand(receiver, RadioMode::Valve);
  }
  return ok;
}

std::optional<bool> UsbTransport::BluetoothRadioOn() {
  const std::string receiver = BluetoothReceiver();
  if (receiver.empty()) return std::nullopt;
  const auto mode = RunRadioCommand(receiver, std::nullopt);
  if (!mode) return std::nullopt;
  return *mode == RadioMode::Bluetooth;
}

void UsbTransport::ProbeMain() {
  // Someone is waiting for each radio or pairing command, so they don't wait for the slow
  // parts below (a pass takes over a second).
  const auto serve = [this] {
    for (auto& o : idle_) {
      TakeRadioCommands(o);
      TakePairing(o);
    }
    RunDeviceChecks();
  };
  while (!stop_) {
    ScanDoorman();   // Doorman Dongles: listed here, opened by the reader thread (also with LH_DOORMAN_ONLY)
    Enumerate(false);
    for (size_t i = 0; i < idle_.size() && !stop_;) {
      serve();
      Open& o = idle_[i];
      if (o.bluetooth) { ++i; continue; }  // nothing can connect to it for now
      KeepAlive(o);
      DeviceInfo di;
      if (!QueryDeviceInfo(o.dev, &di, 2) || di.serial == 0) { ++i; continue; }
      char sn[16];
      snprintf(sn, sizeof sn, "LHR-%08X", di.serial);
      o.info.serial = sn;
      Log(LogLevel::Info, "%s: connected to receiver %s\n", sn, o.receiver.c_str());
      SetReceiver(o, sn);
      o.info.ep = nextEp_++;
      OpenTask setup(openSession_);
      setup.CompleteSetup(o, di.supportsVersioning);
      setup.FlushLogs(*this);
      {
        std::lock_guard lock(pendingMutex_);
        pending_.push_back(o);
      }
      havePending_ = true;
      idle_.erase(idle_.begin() + long(i));
    }
    for (int k = 0; k < 10 && !stop_; ++k) {
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
      serve();
    }
  }
}

void UsbTransport::Stop() {
  {
    std::lock_guard lock(controlMutex_);
    stop_ = true;
  }
  controlCv_.notify_one();
  if (openSession_) openSession_->stop.request_stop();
  if (probe_.joinable()) probe_.join();
  if (thread_.joinable()) thread_.join();
  if (controlThread_.joinable()) controlThread_.join();
  controls_.clear();
  {
    std::lock_guard lock(hapticMutex_);
    haptics_.clear();
    pairing_.clear();
    for (const auto& command : radioCommands_) command->result.set_value(std::nullopt);
    radioCommands_.clear();
  }
  decoder_.Stop();   // what the reader queued is decoded; from here sink calls run inline
  // No more scans or adoptions. A worker in a blocking OS call retains only its own
  // task and the old session. It closes its handle when the call eventually returns.
  if (!opening_.empty()) {
    // Give cancellable reads one short grace period, shared across all devices.
    std::unique_lock lock(openSession_->mutex);
    openSession_->changed.wait_for(lock, std::chrono::milliseconds(100), [&] {
      return std::all_of(opening_.begin(), opening_.end(), [](const auto& o) { return o.task->done; });
    });
  }
  std::vector<std::thread> blocked;
  for (auto& opening : opening_) {
    if (opening.Done()) opening.worker.join();
    else blocked.push_back(std::move(opening.worker));
  }
  platform::RetireThreads(std::move(blocked));
  opening_.clear();
  openSession_.reset();
  for (auto& o : idle_) hid_close(o.dev);
  idle_.clear();
  for (auto& o : pending_) hid_close(o.dev);
  pending_.clear();
  havePending_ = false;
  {
    std::lock_guard lock(receiversMutex_);
    receivers_.clear();
  }
  std::set<DeviceId> detached;
  for (auto& o : open_) { hid_close(o->dev); if (!o->disconnected) detached.insert(o->info.serial); }
  open_.clear();
  {
    std::lock_guard lock(pathsMutex_);
    paths_.clear();
    failedPaths_.clear();
  }
  for (const auto& id : detached) sink_->OnDeviceDetached(id);
  {
    std::vector<std::shared_ptr<DoormanDongle>> dongles;
    std::map<std::string, Hold> pending;
    {
      std::lock_guard lock(doormanMutex_);
      pending.swap(doormanHoldReq_);
      dongles.swap(doorman_);
      doormanFound_.reset();
    }
    for (auto& [_, h] : pending) h.Reply(false);
    for (auto& [_, h] : doormanHeld_) h.Reply(false);
    doormanHeld_.clear();
    doormanShared_.clear();   // the probe thread has ended
    for (const auto& dongle : dongles) dongle->Close();   // no lock held: detaching calls OnDeviceGone
  }
  capture_.Close();
}

void UsbTransport::TrackHealth(double passStart) {
  if (lastPass_ > 0) minutePause_ = std::max(minutePause_, passStart - lastPass_);
  lastPass_ = passStart;
  if (healthFrom_ == 0) { healthFrom_ = passStart; hostSampler_.Sample(); return; }
  if (passStart - healthFrom_ < 60) return;
  const DecodeQueue::Stats d = decoder_.TakeStats();
  Health h;
  h.seconds = passStart - healthFrom_;
  h.longestPauseMs = minutePause_ * 1000;
  h.fullReads = minuteFullReads_;
  h.decodeLagMs = d.maxLag * 1000;
  h.decodeBusyPercent = 100 * d.busy / h.seconds;
  h.queueMax = d.maxDepth;
  h.dropped = d.dropped;
  h.stale = d.stale;
  h.load = hostSampler_.Sample();
  healthFrom_ = passStart;
  minutePause_ = 0;
  minuteFullReads_ = 0;
  // Worth a warning: the reader stood still long enough for a receiver's buffer to overflow, or
  // reports were lost here.
  const bool bad = h.longestPauseMs > 100 || h.dropped || h.stale;
  Log(bad ? LogLevel::Warn : LogLevel::Info,
      "USB (%.0f s): reader paused up to %.0f ms, %llu full reads; decoding up to %.0f ms behind, queue up to %zu, "
      "busy %.0f %%%s; host: %s\n",
      h.seconds, h.longestPauseMs, (unsigned long long)h.fullReads, h.decodeLagMs, h.queueMax, h.decodeBusyPercent,
      h.dropped || h.stale ? (", " + std::to_string(h.dropped + h.stale) + " reports lost (" + std::to_string(h.stale) + " over a second old, " + std::to_string(h.dropped) + " with the queue full)").c_str() : "",
      host::Format(h.load).c_str());
  std::lock_guard lock(healthMutex_);
  lastMinute_ = h;
  if (worstMinute_.seconds == 0 || std::max(h.longestPauseMs, h.decodeLagMs) > std::max(worstMinute_.longestPauseMs, worstMinute_.decodeLagMs))
    worstMinute_ = h;
}

UsbTransport::Health UsbTransport::LastMinute() const {
  std::lock_guard lock(healthMutex_);
  return lastMinute_;
}

UsbTransport::Health UsbTransport::WorstMinute() const {
  std::lock_guard lock(healthMutex_);
  return worstMinute_;
}

std::vector<EndpointInfo> UsbTransport::Endpoints() const {
  std::vector<EndpointInfo> v;
  for (auto& o : open_) v.push_back(o->info);
  for (const auto& dongle : DoormanDongles())
    for (auto& e : dongle->Endpoints()) v.push_back(e);
  return v;
}

void UsbTransport::Haptic(const DeviceId& serial, double frequency, double amplitude, double duration) {
  std::lock_guard lock(hapticMutex_);
  // Coalesce by device: a newer command replaces a pending one.
  for (auto it = haptics_.begin(); it != haptics_.end();) {
    if (it->serial == serial && it->powerOff) return;
    // Only pending pulses: a queued light-mode command must still go out.
    if (it->serial == serial && it->opticalMode < 0) it = haptics_.erase(it); else ++it;
  }
  if (haptics_.size() < kMaxCommands) haptics_.push_back({serial, HapticReport(frequency, amplitude, duration), HostNow() + 0.1});
}

void UsbTransport::PowerOff(const DeviceId& serial) {
  std::lock_guard lock(hapticMutex_);
  std::erase_if(haptics_, [&](const auto& command) { return command.serial == serial; });
  if (haptics_.size() < kMaxCommands) haptics_.push_back({serial, PowerOffReport(), HostNow() + 1.0, true});
}

void UsbTransport::SetOpticalSubProtocol(const DeviceId& serial, int sub) {
  std::lock_guard lock(hapticMutex_);
  if (haptics_.size() < kMaxCommands) haptics_.push_back({serial, OpticalSubProtocolReport(sub), HostNow() + 1.0, false, sub});
}

void UsbTransport::CommandResult(const DeviceCommandResult& result) {
  if (opts_.onCommandResult) decoder_.Call([cb = opts_.onCommandResult, result](IInputSink*) { cb(result); });
  else if (std::strcmp(result.status, "written") != 0)
    Log(LogLevel::Debug, "%s: %s %s (%d bytes)\n", result.serial.c_str(),
        result.powerOff ? "power-off" : result.opticalMode >= 0 ? "light mode" : "haptic", result.status, result.bytes);
}

void UsbTransport::Dispatch(const HapticCommand& command) {
  if (HostNow() > command.deadline) {
    CommandResult(command.Result("expired"));
    return;
  }

  // Only the reader consults the live routing state. Bind the job to this particular open.
  Endpoint target, confirmedReceiver;
  int wirelessMatches = 0;
  for (const auto& o : open_) {
    if (o->disconnected || o->info.serial != command.serial) continue;
    // A cable carries mode and verbosity directly even if the device is still paired.
    if (command.opticalMode >= 0 && o->info.kind == EndpointKind::Imu) {
      target = o;
      break;
    }
    if (o->info.kind != EndpointKind::Wireless) continue;
    // A previous receiver can still be open after the device pairs to another.
    ++wirelessMatches;
    if (o->radioIdentityConfirmed && (!confirmedReceiver || o->lastData > confirmedReceiver->lastData))
      confirmedReceiver = o;
    target = wirelessMatches == 1 ? o : confirmedReceiver;
  }

  if (!QueueControl({target, command})) CommandResult(command.Result("queue-full"));
}

void UsbTransport::SendCommand(const HapticCommand& command, const Endpoint& endpoint) {
  auto result = command.Result("not-connected");
  // Earlier transfers can take longer than the entire lifetime of a pulse.
  if (HostNow() > command.deadline) {
    result.status = "expired";
  } else if (endpoint) {
    if (!endpoint->disconnected && !endpoint->paired) {
      const auto send = [&](const auto& report) {
        if (HostNow() > command.deadline) { result.status = "expired"; return false; }
        result.bytes = hid_send_feature_report(endpoint->dev, report.data(), report.size());
        const bool ok = result.bytes == int(report.size());
        result.status = ok ? "written" : "write-failed";
        return ok;
      };
      if (endpoint->info.kind == EndpointKind::Imu) {
        if (send(WiredModeReport(command.opticalMode))) send(WiredVerbosityReport());
      } else {
        send(command.report);
      }
    }
  } else {
    // Only a command with no Valve endpoint can fall back to a Doorman Dongle.
    for (const auto& oh : DoormanDongles()) {
      if (HostNow() > command.deadline) { result.status = "expired"; break; }
      if (command.opticalMode >= 0) {
        if (!oh->Command(command.serial, WiredModeReport(command.opticalMode), &result.status, command.deadline, 2)) continue;
        if (std::strcmp(result.status, "written") == 0 &&
            !oh->Command(command.serial, WiredVerbosityReport(), &result.status, command.deadline, 2))
          result.status = "not-connected";
      } else if (!oh->Command(command.serial, command.report, &result.status, command.deadline)) {
        continue;
      }
      if (std::strcmp(result.status, "written") == 0) result.bytes = command.opticalMode >= 0 ? 2 : int(command.report.size());
      break;
    }
  }
  CommandResult(result);
}

void UsbTransport::ServeReceiver(const Endpoint& endpoint) {
  if (endpoint->receiver.empty() || endpoint->serving || endpoint->paired) return;
  {
    std::lock_guard lock(hapticMutex_);
    if (std::none_of(pairing_.begin(), pairing_.end(), [&](const auto& p) { return p.receiver == endpoint->receiver; }) &&
        std::none_of(radioCommands_.begin(), radioCommands_.end(), [&](const auto& c) { return c->receiver == endpoint->receiver; })) return;
  }
  // Leave the requests in their original queues until dispatch so pairing can be
  // superseded and a radio query can time out while another device is blocked.
  endpoint->serving = true;
  if (!QueueControl({endpoint, [this](Active& ep) {
    ep.serving = false;
    ep.paired = TakePairing(ep);
    if (!ep.paired) TakeRadioCommands(ep);
  }})) endpoint->serving = false;
}

void UsbTransport::Run() {
  // Mirrors CLighthouseUsbThread::Run: poll each endpoint for up to 10 reports
  // per pass; sleep 1 ms if a pass took < 0.5 ms.
  struct Rep { unsigned char buf[64]; int n; double t; };
  Rep reps[10];
  healthFrom_ = lastPass_ = 0;
  const std::string priority = RaiseThreadPriority(ThreadPriority::Realtime);
  bool priorityLogged = false;
  while (!stop_) {
    if (!priorityLogged) {   // the decoding thread's too, once it has set its own
      const std::string decoding = decoder_.Priority();
      if (!decoding.empty() || !decoder_.Threaded()) {
        Log(LogLevel::Info, "thread priority: reads %s, tracking %s\n", priority.c_str(), decoding.empty() ? "inline" : decoding.c_str());
        priorityLogged = true;
      }
    }
    const double passStart = HostNow();
    TrackHealth(passStart);
    if (havePending_) {
      std::vector<Open> ready;
      {
        std::lock_guard lock(pendingMutex_);
        ready.swap(pending_);
        havePending_ = false;
      }
      for (auto& o : ready) {
        capture_.WriteEndpoint(o.info);
        decoder_.AddEndpoint(o.info);
        if (o.info.kind == EndpointKind::Imu && o.receiver.empty()) doormanCarriers_.AddWired(o.info.serial);
        open_.push_back(std::make_shared<Active>(std::move(o)));
        if (open_.back()->wantVersion) RequestVersion(open_.back());
      }
    }
    if (haveCaptureRequest_) {
      // Queued before the request counts as taken (FinishCapture).
      std::lock_guard lock(captureMutex_);
      if (captureRequest_) {
        capture_.Request(*captureRequest_);
        if (!captureRequest_->empty()) {
          for (const auto& o : open_) capture_.WriteEndpoint(o->info);
          // Doorman Dongle devices too: they wrote theirs when they attached, before this
          // file existed, and without them every report of theirs in it was unreadable (a
          // recording started mid-session had no Doorman devices at all).
          for (const auto& dongle : DoormanDongles())
            for (const auto& e : dongle->Endpoints()) capture_.WriteEndpoint(e);
        }
      }
      captureRequest_.reset();
      haveCaptureRequest_ = false;
    }
    if (capture_.TakeOpenFailure()) Log(LogLevel::Error, "cannot open the capture file\n");
    std::vector<HapticCommand> commands;
    { std::lock_guard lock(hapticMutex_); commands.swap(haptics_); }
    for (const auto& command : commands) Dispatch(command);
    for (const auto& endpoint : open_) {
      auto& o = *endpoint;
      std::unique_lock io(o.io, std::try_to_lock);
      if (!io) continue;  // only this endpoint is busy with a feature report
      ServeReceiver(endpoint);
      if (o.paired) {
        // Pairing takes the receiver from its device. Reopen it to pick up the new one.
        o.disconnected = true;
        decoder_.Call([serial = o.info.serial](IInputSink* sink) { sink->OnDeviceDetached(serial); });
        continue;
      }
      // Re-request the wireless protocol if no transition packet arrived (0x3cca50 retry).
      if (o.versionRequestTime != 0 && o.versionWrite != VersionWrite::Queued) {
        const auto w = decoder_.State(o.info.ep);
        // A full queue left the parser at its old version. That is not an answer.
        if (o.versionWrite == VersionWrite::Idle && w.wireless && w.protocolVersion != 2) o.versionRequestTime = 0;
        else if (passStart - o.versionRequestTime > 0.5) RequestVersion(endpoint);
      }
      WakeDarkDevice(endpoint, passStart);
      int count = 0;
      for (; count < 10; count++) {
        reps[count].n = hid_read(o.dev, reps[count].buf, sizeof reps[count].buf);
        reps[count].t = HostNow();
        if (reps[count].n <= 0) {
          if (reps[count].n < 0) o.disconnected = true;
          break;
        }
        o.rxBytes += uint64_t(reps[count].n); o.rxReports++;
      }
      if (count == 10) ++minuteFullReads_;
      if (passStart - o.rateT >= 1.0) {          // receiver link stats (Receivers())
        const double dt = o.rateT > 0 ? passStart - o.rateT : 0;
        if (dt > 0) {
          o.kBytesPerSec = double(o.rxBytes - o.rateBytes) / dt / 1000;
          o.reportsPerSec = double(o.rxReports - o.rateReports) / dt;
        }
        o.rateT = passStart; o.rateBytes = o.rxBytes; o.rateReports = o.rxReports;
        if (!o.receiver.empty() && o.info.kind == EndpointKind::Wireless) {
          std::lock_guard lock(receiversMutex_);
          auto it = receivers_.find(o.receiver);
          if (it != receivers_.end()) {
            it->second.kBytesPerSec = o.kBytesPerSec; it->second.framesPerSec = o.reportsPerSec;
            it->second.linked = !it->second.connected.empty() && o.reportsPerSec > 50;
          }
        }
      }
      for (int i = 0; i < count; i++) {
        const bool last = i == count - 1;
        if (o.info.kind == EndpointKind::Wireless) {
          // After a disconnect or a radio gap, the first data may be another device paired to this
          // receiver. Then it's reopened as one that has no device, as after pairing, and the new device
          // set up when the probe picks it up; its data isn't decoded as the old one's meanwhile.
          const uint8_t id = reps[i].buf[0];
          const bool data = id == 0x23 || id == 0x24;
          // A receiver that doesn't answer is asked again, every kDeviceRecheck for kDeviceCheck: the
          // check without that missed a switch live. The probe thread asks (RunDeviceChecks); this
          // thread only queues the check and reads its answer, so it never waits on the receiver.
          if (id == 0x26 || (data && o.lastData > 0 && reps[i].t - o.lastData > kRadioGap)) {
            o.radioIdentityConfirmed = false;
            o.checkDevice = true;
            o.checkUntil = reps[i].t + kDeviceCheck;
            o.nextCheck = 0;
            // An answer asked for before this may be about the device that was there before.
            if (o.checkPending) {
              o.checkPending = false;
              runningChecks_.erase(o.path);
            }
          }
          if (o.checkPending) {
            std::optional<int> other;
            {
              std::lock_guard lock(hapticMutex_);
              other = runningChecks_[o.path]->result;
            }
            if (other) {
              o.checkPending = false;
              runningChecks_.erase(o.path);
              if (*other >= 0 || reps[i].t > o.checkUntil) o.checkDevice = false;
              else o.nextCheck = reps[i].t + kDeviceRecheck;
              if (*other == 1) {
                o.disconnected = true;
                break;
              }
              if (*other == 0) o.radioIdentityConfirmed = true;
              // The check's device-info request leaves the device sending no light until its
              // protocol version is requested again, as it is after the same request when a
              // device is first set up. Without this an Index controller switched off and on
              // was located for half a second, then had no optical samples for the rest of the
              // session, its buttons still working.
              if (o.wantVersion) RequestVersion(endpoint);
            }
          }
          if (data && o.checkDevice && !o.checkPending && reps[i].t >= o.nextCheck) {
            auto check = std::make_shared<DeviceCheck>();
            check->path = o.path;
            check->serial = o.info.serial;
            check->receiver = o.receiver;
            runningChecks_[o.path] = check;
            o.checkPending = true;
            std::lock_guard lock(hapticMutex_);
            deviceChecks_.push_back(check);
          }
          if (data) o.lastData = reps[i].t;
        }
        capture_.WriteReport(reps[i].t, o.info.ep, last, reps[i].buf, size_t(reps[i].n));
        decoder_.OnReport(reps[i].t, o.info.ep, last, reps[i].buf, size_t(reps[i].n));
      }
      // The decoding thread's view, as of its last batch: a new radio epoch shows up a pass or so late.
      if (o.info.kind == EndpointKind::Wireless && !o.disconnected) {
        const uint64_t generation = decoder_.State(o.info.ep).generation;
        if (generation > o.generation) {
          o.generation = generation;
          Log(LogLevel::Info, "%s: radio epoch changed; resetting protocol and timestamp state\n", o.info.serial.c_str());
          if (o.wantVersion) RequestVersion(endpoint);
          o.lightAt = o.imuAt = passStart;   // a new parser: its counts start over
          o.lightPackets = o.imuPackets = 0;
          o.wakes = 0;
        }
      }
      // A receiver whose device went silent (a USB stall on a headset's hub left Index controllers
      // dead until a dongle reset): keepalive it as stock does, then reopen it as one with no device.
      // Bluetooth-mode receivers get no Valve data by design; closing one would forget it for set_radio_mode_valve.
      bool liveElsewhere = false;
      if (!o.disconnected && !o.bluetooth && o.lastData > 0 &&
          passStart - o.lastData > kRadioGap) {
        if (passStart - o.lastData > kSilentReopen) {
          Log(LogLevel::Info, "%s: no data for %.1fs; reopening receiver %s\n", o.info.serial.c_str(), passStart - o.lastData, o.receiver.c_str());
          o.disconnected = true;
          // Handed over (USB cable, another receiver or a Doorman Dongle): close this one but keep the device attached.
          for (const auto& other : open_)
            if (!other->disconnected && other->info.serial == o.info.serial) liveElsewhere = true;
          for (const auto& dongle : DoormanDongles())
            for (const auto& serial : dongle->Connected())
              if (serial == o.info.serial) liveElsewhere = true;
        } else if (passStart - o.lastKeepalive >= 1.0) {
          QueueControl({endpoint, [this](Active& ep) { KeepAlive(ep); }});
          o.lastKeepalive = passStart;
        }
      }
      if (o.disconnected && !liveElsewhere)
        decoder_.Call([serial = o.info.serial](IInputSink* sink) { sink->OnDeviceDetached(serial); });
    }
    PumpDoorman(HostNow());
    // Unplugged: close it and forget its path, so the probe thread reopens it when it
    // comes back (as a new endpoint; the device keeps its id).
    for (auto it = open_.begin(); it != open_.end();) {
      const auto& o = **it;
      if (!o.disconnected) { ++it; continue; }
      Log(LogLevel::Info, "%s: unplugged (%s)\n", o.info.serial.c_str(), o.path.c_str());
      if (!o.receiver.empty()) DropReceiver(o.receiver);
      hid_close(o.dev);
      decoder_.RemoveEndpoint(o.info.ep);
      if (o.info.kind == EndpointKind::Imu && o.receiver.empty()) doormanCarriers_.RemoveWired(o.info.serial);
      {
        std::lock_guard lock(pathsMutex_);
        paths_.erase(o.path);
      }
      it = open_.erase(it);
    }
    if (HostNow() - passStart < 0.0005) platform::SleepFor(std::chrono::milliseconds(1));
  }
}

}  // namespace lh::usb
