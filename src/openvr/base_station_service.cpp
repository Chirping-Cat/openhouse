#include "base_station_service.hpp"

#include <algorithm>
#include <chrono>
#include <system_error>
#include <filesystem>
#include <vector>

#include "platform/platform.hpp"

#ifdef _WIN32
#include <windows.h>
#else
#include <csignal>
#include <fcntl.h>
#include <pthread.h>
#include <cerrno>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>
extern char** environ;
#endif

namespace lh::openvr {

namespace {
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;
constexpr size_t kQueueLimit = 64;
std::string Line(const nlohmann::json& j) {
  return j.dump(-1, ' ', false, nlohmann::json::error_handler_t::replace) + "\n";
}
#ifdef _WIN32
constexpr const char* kExe = "openhouse-basestations.exe";
#else
constexpr const char* kExe = "openhouse-basestations";
#endif
// Installed in the data directory (with the overlay); OPENHOUSE_BASESTATIONS points at another one.
std::string HelperPath() {
  const std::string o = lh::platform::Env("OPENHOUSE_BASESTATIONS");
  return !o.empty() ? o : lh::platform::DataDirectory() + "/" + kExe;
}
}  // namespace

BaseStationService::~BaseStationService() { Stop(""); }

void BaseStationService::Tick(double now) {
  if (stopped_ || running_) return;
  if (worker_.joinable()) worker_.join();
  if (now < nextStart_) return;
#ifndef _WIN32
  if (pid_ > 0 && waitpid(pid_, nullptr, WNOHANG) == 0) return;
  pid_ = 0;
#endif
  if (!Spawn()) {
    nextStart_ = now + 60;
    return;
  }
  {
    std::lock_guard l(mutex_);
    nextStart_ = now + backoff_;
    backoff_ = std::min(backoff_ * 2, 300.0);
    if (!config_.empty()) commands_.push_back(config_);
    running_ = true;
  }
  try {
    worker_ = std::thread([this] { PipeLoop(); });
  } catch (const std::system_error&) {
    Closed("could not start base station pipe worker");
  }
}

bool BaseStationService::Send(const nlohmann::json& j, std::string* error) {
  auto line = Line(j);
  std::lock_guard l(mutex_);
  if (stopped_ || !running_) *error = "base station management isn't running";
  else if (commands_.size() >= kQueueLimit) *error = "base station command queue full";
  else if (line.size() > 65536) *error = "base station command too large";
  else {
    commands_.push_back(std::move(line));
    wake_.notify_one();
    return true;
  }
  return false;
}

bool BaseStationService::SetConfig(const nlohmann::json& config) {
  auto c = config;
  c["cmd"] = "config";
  auto line = Line(c);
  std::lock_guard l(mutex_);
  if (stopped_ || (running_ && commands_.size() >= kQueueLimit)) return false;
  config_ = std::move(line);
  if (running_) {
    commands_.push_back(config_);
    wake_.notify_one();
  }
  return true;
}

nlohmann::json BaseStationService::Status() const {
  std::lock_guard l(mutex_);
  nlohmann::json s = status_;
  s["running"] = running_.load();
  if (!commandError_.empty()) s["commandError"] = commandError_;
  return s;
}

void BaseStationService::Stop(const std::string& state) {
  {
    std::lock_guard l(mutex_);
    if (stopped_) return;
    deadline_ = Clock::now() + 2s;
    stopped_ = true;
    // One reserved slot for exit. The deadline covers the backlog, exit and stdout closing.
    if (running_) commands_.push_back(Line({{"cmd", "exit"}, {"state", state}}));
  }
  wake_.notify_one();
  if (worker_.joinable()) worker_.join();
#ifndef _WIN32
  if (pid_ > 0) waitpid(pid_, nullptr, WNOHANG);
#endif
}

bool BaseStationService::Spawn() {
  const std::string exe = HelperPath();
  std::error_code ec;
  if (!std::filesystem::exists(lh::platform::FsPath(exe), ec)) {
    if (!missingLogged_) log_(1, "base station management unavailable: " + exe + " is missing");
    missingLogged_ = true;
    std::lock_guard l(mutex_);
    status_ = {{"library", false}, {"adapter", false}, {"error", "openhouse-basestations is missing (reinstall openhouse)"}};
    return false;
  }
#ifdef _WIN32
  SECURITY_ATTRIBUTES sa{sizeof sa, nullptr, TRUE};
  HANDLE inRead = nullptr, inWrite = nullptr, outRead = nullptr, outWrite = nullptr;
  if (!CreatePipe(&inRead, &inWrite, &sa, 0)) return false;
  if (!CreatePipe(&outRead, &outWrite, &sa, 0)) { CloseHandle(inRead); CloseHandle(inWrite); return false; }
  DWORD mode = PIPE_NOWAIT;
  if (!SetNamedPipeHandleState(inWrite, &mode, nullptr, nullptr)) {
    CloseHandle(inRead); CloseHandle(inWrite); CloseHandle(outRead); CloseHandle(outWrite);
    log_(1, "base station helper pipe cannot be made non-blocking");
    return false;
  }
  SetHandleInformation(inWrite, HANDLE_FLAG_INHERIT, 0);
  SetHandleInformation(outRead, HANDLE_FLAG_INHERIT, 0);
  // Only its own pipes and stderr are inherited (PROC_THREAD_ATTRIBUTE_HANDLE_LIST), not every inheritable
  // handle of the host: the helper outlives vrserver, and a socket of vrserver's it held would keep its port.
  // stderr only when it's a handle that can be inherited, else NUL (the list takes nothing else).
  HANDLE err = GetStdHandle(STD_ERROR_HANDLE), nul = nullptr;
  DWORD errInfo = 0;
  if (!err || err == INVALID_HANDLE_VALUE || !GetHandleInformation(err, &errInfo) || !(errInfo & HANDLE_FLAG_INHERIT)) {
    nul = CreateFileW(L"NUL", GENERIC_WRITE, FILE_SHARE_READ | FILE_SHARE_WRITE, &sa, OPEN_EXISTING, 0, nullptr);
    if (nul == INVALID_HANDLE_VALUE) nul = nullptr;
    err = nul;
  }
  HANDLE inherited[3] = {inRead, outWrite, err};
  SIZE_T attrSize = 0;
  InitializeProcThreadAttributeList(nullptr, 1, 0, &attrSize);
  std::vector<char> attrBuffer(attrSize);
  const auto attrs = reinterpret_cast<LPPROC_THREAD_ATTRIBUTE_LIST>(attrBuffer.data());
  const bool attrsMade = attrSize && InitializeProcThreadAttributeList(attrs, 1, 0, &attrSize);
  const bool listed = attrsMade && UpdateProcThreadAttribute(attrs, 0, PROC_THREAD_ATTRIBUTE_HANDLE_LIST, inherited,
                                                              (err ? 3 : 2) * sizeof(HANDLE), nullptr, nullptr);
  STARTUPINFOEXW si{};
  si.StartupInfo.cb = sizeof si;
  si.StartupInfo.dwFlags = STARTF_USESTDHANDLES;
  si.StartupInfo.hStdInput = inRead;
  si.StartupInfo.hStdOutput = outWrite;
  si.StartupInfo.hStdError = err;
  si.lpAttributeList = attrs;
  PROCESS_INFORMATION pi{};
  const std::filesystem::path path = lh::platform::FsPath(exe);
  std::wstring cmd = L"\"" + path.wstring() + L"\"";
  bool ok = false;
  // Out of SteamVR's job when it allows it: it turns the stations off after vrserver has gone.
  // (Without the list it isn't started: everything would be inherited again.)
  if (listed)
    for (DWORD flags : {DWORD(CREATE_BREAKAWAY_FROM_JOB | CREATE_NO_WINDOW), DWORD(CREATE_NO_WINDOW)})
      if (CreateProcessW(nullptr, cmd.data(), nullptr, nullptr, TRUE, flags | EXTENDED_STARTUPINFO_PRESENT, nullptr,
                         path.parent_path().c_str(), &si.StartupInfo, &pi)) { ok = true; break; }
  if (attrsMade) DeleteProcThreadAttributeList(attrs);
  if (nul) CloseHandle(nul);
  CloseHandle(inRead);
  CloseHandle(outWrite);
  if (!listed) log_(1, "base station helper not started: its inherited handles couldn't be limited");
  if (!ok) { CloseHandle(inWrite); CloseHandle(outRead); return false; }
  CloseHandle(pi.hThread);
  CloseHandle(pi.hProcess);
  in_ = inWrite;
  out_ = outRead;
#else
  int inPipe[2], outPipe[2];
  if (pipe2(inPipe, O_CLOEXEC) != 0) return false;
  if (pipe2(outPipe, O_CLOEXEC) != 0) { close(inPipe[0]); close(inPipe[1]); return false; }
  if (fcntl(inPipe[1], F_SETFL, O_NONBLOCK) < 0 || fcntl(outPipe[0], F_SETFL, O_NONBLOCK) < 0) {
    close(inPipe[0]); close(inPipe[1]); close(outPipe[0]); close(outPipe[1]);
    return false;
  }
  posix_spawn_file_actions_t files;
  posix_spawn_file_actions_init(&files);
  posix_spawn_file_actions_adddup2(&files, inPipe[0], 0);
  posix_spawn_file_actions_adddup2(&files, outPipe[1], 1);
  posix_spawn_file_actions_addopen(&files, 2, "/dev/null", O_WRONLY, 0);
  posix_spawnattr_t attr;
  posix_spawnattr_init(&attr);
  posix_spawnattr_setflags(&attr, POSIX_SPAWN_SETSID);   // not taken down with the host's process group
  std::string a0 = exe;
  char* argv[] = {a0.data(), nullptr};
  pid_t pid = 0;
  const bool ok = posix_spawn(&pid, argv[0], &files, &attr, argv, environ) == 0;
  posix_spawnattr_destroy(&attr);
  posix_spawn_file_actions_destroy(&files);
  close(inPipe[0]);
  close(outPipe[1]);
  if (!ok) { close(inPipe[1]); close(outPipe[0]); return false; }
  pid_ = pid;
  in_ = inPipe[1];
  out_ = outPipe[0];
#endif
  return true;
}

// One owner for both pipe ends. Never wait for the helper with the queue lock held.
// A partial write is a prefix of the current JSON line, never the next command.
void BaseStationService::PipeLoop() {
#ifndef _WIN32
  sigset_t blocked;
  sigemptyset(&blocked);
  sigaddset(&blocked, SIGPIPE);
  pthread_sigmask(SIG_BLOCK, &blocked, nullptr);
#endif
  std::string buffer, line, error;
  size_t sent = 0;
  Clock::time_point writeDeadline;
  char chunk[4096];
  for (;;) {
    if (stopped_ && Clock::now() >= deadline_) {
      if (!line.empty()) error = "base station command timed out at shutdown";
      break;
    }
    if (line.empty()) {
      std::lock_guard l(mutex_);
      if (!commands_.empty()) {
        line = std::move(commands_.front());
        commands_.pop_front();
        sent = 0;
        writeDeadline = Clock::now() + 2s;
      }
    }
    bool progress = false;
    if (!line.empty()) {
      if (Clock::now() >= writeDeadline) { error = "base station command write timed out"; break; }
#ifdef _WIN32
      DWORD written = 0;
      if (!WriteFile(in_, line.data() + sent, DWORD(line.size() - sent), &written, nullptr)) {
        error = "base station pipe write failed (" + std::to_string(GetLastError()) + ")";
        break;
      }
#else
      ssize_t written = write(in_, line.data() + sent, line.size() - sent);
      if (written < 0) {
        if (errno != EAGAIN && errno != EINTR) { error = "base station pipe write failed"; break; }
        written = 0;
      }
#endif
      sent += size_t(written);
      progress = written != 0;
      if (sent == line.size()) line.clear();
    }
#ifdef _WIN32
    DWORD available = 0, n = 0;
    if (!PeekNamedPipe(out_, nullptr, 0, nullptr, &available, nullptr)) break;
    if (available && (!ReadFile(out_, chunk, sizeof chunk, &n, nullptr) || n == 0)) break;
#else
    ssize_t n = read(out_, chunk, sizeof chunk);
    if (!n || (n < 0 && errno != EAGAIN && errno != EINTR)) break;
#endif
    if (n <= 0) {
      if (!progress) {
        std::unique_lock l(mutex_);
        wake_.wait_for(l, 10ms, [&] { return line.empty() && !commands_.empty(); });
      }
      continue;
    }
    buffer.append(chunk, size_t(n));
    for (size_t nl; (nl = buffer.find('\n')) != std::string::npos;) {
      const std::string line = buffer.substr(0, nl);
      buffer.erase(0, nl + 1);
      const auto j = nlohmann::json::parse(line, nullptr, false);
      if (!j.is_object()) continue;
      const std::string type = j.value("type", std::string());
      if (type == "status") {
        std::lock_guard l(mutex_);
        status_ = j;
        commandError_.clear();
        if (j.value("adapter", false)) backoff_ = 5;   // a helper that got this far isn't crash-looping
      } else if (type == "log") {
        const std::string level = j.value("level", std::string("info"));
        if (!stopped_) log_(level == "error" ? 2 : level == "warn" ? 1 : 0, "base stations: " + j.value("text", std::string()));
      }
    }
  }
  if (!line.empty() && error.empty()) error = "base station helper closed during a command";
  if (sent && !line.empty()) error = "incomplete base station command after " + std::to_string(sent) + " bytes: " + error;
  Closed(error);
}

void BaseStationService::Closed(const std::string& error) {
#ifdef _WIN32
  CloseHandle(out_);
  CloseHandle(in_);
#else
  close(out_);
  close(in_);
#endif
  std::string failure = error;
  {
    std::lock_guard l(mutex_);
    if (failure.empty() && !commands_.empty()) failure = "base station helper closed with pending commands";
    commands_.clear();  // never replay power/channel changes on a replacement helper
    if (!failure.empty()) commandError_ = failure;
    status_["error"] = stopped_ ? "" : "Base station helper stopped; starting it again";
    running_ = false;
  }
  if (!failure.empty()) log_(2, failure);
  else if (!stopped_) log_(1, "base station helper exited; started again in a while");
}

}  // namespace lh::openvr
