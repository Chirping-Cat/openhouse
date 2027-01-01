#pragma once

#include <memory>
#include <thread>
#include <vector>
#include "platform.hpp"
#ifndef _WIN32
#include <dlfcn.h>
#endif

namespace lh::platform {

// Only for self-contained work with no references back to the caller. A shared_ptr protects
// the data, but the host can also unload the driver while a thread is still inside hidapi.
// Normal shutdown joins all workers and never needs a loader reference.
static void RetireThreads(std::vector<std::thread> workers) {
  if (workers.empty()) return;
#ifdef _WIN32
  struct Retired {
    HMODULE module;
    std::vector<std::thread> workers;
    static void CALLBACK Join(PTP_CALLBACK_INSTANCE callback, void* context) {
      std::unique_ptr<Retired> retired(static_cast<Retired*>(context));
      FreeLibraryWhenCallbackReturns(callback, retired->module);
      CallbackMayRunLong(callback);
      for (auto& worker : retired->workers) worker.join();
    }
  };
  HMODULE module = nullptr;
  if (GetModuleHandleExW(GET_MODULE_HANDLE_EX_FLAG_FROM_ADDRESS, reinterpret_cast<LPCWSTR>(&Retired::Join), &module)) {
    if (module != GetModuleHandleW(nullptr)) {
      auto* retired = new Retired{module, std::move(workers)};
      if (TrySubmitThreadpoolCallback(Retired::Join, retired, nullptr)) return;
      // The pool couldn't accept the work. Keep the loader reference for process lifetime.
      workers = std::move(retired->workers);
      delete retired;
    }
    for (auto& worker : workers) worker.detach();
    return;
  }
#elif defined(RTLD_NODELETE) && defined(RTLD_NOLOAD)
  Dl_info info{};
  if (dladdr(reinterpret_cast<void*>(&RetireThreads), &info) && info.dli_fname) {
    // An executable can't be unloaded. For a DSO there is no safe final dlclose from
    // inside the worker itself. Promote only a module with outstanding, blocked work.
    std::error_code ec;
    const bool executable = std::filesystem::equivalent(info.dli_fname, "/proc/self/exe", ec);
    void* module = executable ? nullptr : dlopen(info.dli_fname, RTLD_LAZY | RTLD_NOLOAD | RTLD_NODELETE);
    if (module) dlclose(module);
    if (executable || module) {
      for (auto& worker : workers) worker.detach();
      return;
    }
  }
#endif
  // If the loader couldn't guarantee residency, never return into unmapped code.
  for (auto& worker : workers) worker.join();
}

}  // namespace lh::platform
