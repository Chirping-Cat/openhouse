// Run in a separate process. Returning from the blocked call into an unloaded module is
// precisely the crash this test is meant to catch.
#include <atomic>
#include <chrono>
#include <cstdio>
#include <string_view>
#include <thread>
#ifdef _WIN32
#include <windows.h>
#else
#include <dlfcn.h>
#endif

namespace {
bool succeed = true;
std::atomic<bool> release{false}, exited{false};
std::atomic<int> closes{0};
bool Block() {
  // Observe thread exit from the host, including a failed open with no hid_close.
  struct Signal { ~Signal() { exited = true; } };
  thread_local Signal signal;
  (void)signal;
  while (!release) std::this_thread::sleep_for(std::chrono::milliseconds(1));
  return succeed;
}
void Closed() { ++closes; }
}  // namespace

int main(int argc, char** argv) {
  if (argc == 3 && std::string_view(argv[2]) == "fail") succeed = false;
  else if (argc != 2) return 1;
  using Open = bool (*)(bool (*)(), void (*)());
#ifdef _WIN32
  const auto module = LoadLibraryA(argv[1]);
  const auto open = module ? reinterpret_cast<Open>(GetProcAddress(module, "StopDuringOpen")) : nullptr;
#else
  const auto module = dlopen(argv[1], RTLD_NOW | RTLD_LOCAL);
  const auto open = module ? reinterpret_cast<Open>(dlsym(module, "StopDuringOpen")) : nullptr;
#endif
  if (!open || !open(Block, Closed)) {
    std::puts("Could not start the blocked USB open");
    return 1;
  }
#ifdef _WIN32
  if (!FreeLibrary(module) || !GetModuleHandleA(argv[1])) return 2;
#else
  if (dlclose(module) != 0) return 2;
  void* resident = dlopen(argv[1], RTLD_LAZY | RTLD_NOLOAD);
  if (!resident) return 2;
  dlclose(resident);
#endif
  if (closes != 0) return 3;
  release = true;
  for (int i = 0; i < 200; ++i) {
    bool finished = exited && closes == (succeed ? 1 : 0);
#ifdef _WIN32
    // The thread pool must drop its temporary reference after the last worker exits.
    finished = finished && !GetModuleHandleA(argv[1]);
#endif
    if (finished) return 0;
    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  std::printf("Expected %d close(s) and completed cleanup, saw %d close(s)\n", int(succeed), closes.load());
  return 4;
}
