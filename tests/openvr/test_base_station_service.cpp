#include "openvr/base_station_service.hpp"

#include <gtest/gtest.h>
#include <chrono>
#include <cstdlib>
#include <string>
#include <thread>
#include "platform/platform.hpp"

namespace {
using namespace std::chrono_literals;
using lh::openvr::BaseStationService;
void SetVariable(const char* name, const std::string& value) {
#ifdef _WIN32
  _putenv_s(name, value.c_str());
#else
  if (value.empty()) unsetenv(name); else setenv(name, value.c_str(), 1);
#endif
}

class StationPipe : public testing::Test {
 protected:
  const std::string oldPath = lh::platform::Env("OPENHOUSE_BASESTATIONS");
  const std::string oldMode = lh::platform::Env("LH_TEST_HELPER");
  BaseStationService service{[](int, const std::string&) {}};
  void SetUp() override {
    SetVariable("OPENHOUSE_BASESTATIONS", LH_TEST_BASE_HELPER);
    ASSERT_EQ(lh::platform::Env("OPENHOUSE_BASESTATIONS"), LH_TEST_BASE_HELPER);
  }
  void TearDown() override {
    service.Stop("");
    SetVariable("OPENHOUSE_BASESTATIONS", oldPath);
    SetVariable("LH_TEST_HELPER", oldMode);
  }
  template<class Predicate> bool Wait(Predicate ready) {
    const auto until = std::chrono::steady_clock::now() + 3s;
    do {
      if (ready(service.Status())) return true;
      std::this_thread::sleep_for(5ms);
    } while (std::chrono::steady_clock::now() < until);
    return false;
  }
  bool Start(const char* mode) {
    SetVariable("LH_TEST_HELPER", mode);
    service.Tick(1);
    return Wait([](const auto& s) { return s.value("ready", false); });
  }
};

TEST_F(StationPipe, FullPipeDoesNotBlockCommandsStatusOrShutdown) {
  ASSERT_TRUE(Start("blocked"));
  std::string error;
  const auto start = std::chrono::steady_clock::now();
  const nlohmann::json large = {{"cmd", "scan"}, {"padding", std::string(60000, 'x')}};
  ASSERT_TRUE(service.Send(large, &error));
  bool full = false;
  for (int i = 0; i < 100; ++i)
    if (!service.Send(large, &error)) { full = true; break; }
  EXPECT_TRUE(full);
  EXPECT_NE(error.find("full"), std::string::npos);
  EXPECT_TRUE(service.Status().value("running", false));
  EXPECT_LT(std::chrono::steady_clock::now() - start, 500ms);
  service.Stop("standby");
  EXPECT_LT(std::chrono::steady_clock::now() - start, 3s);
  EXPECT_FALSE(service.Send({{"cmd", "scan"}}, &error));
  EXPECT_FALSE(service.Status().value("commandError", std::string()).empty());
}

TEST_F(StationPipe, BrokenInputFailsAsynchronouslyAndRejectsFurtherCommands) {
  ASSERT_TRUE(Start("closed"));
  std::string error;
  ASSERT_TRUE(service.Send({{"cmd", "scan"}}, &error));
  ASSERT_TRUE(Wait([](const auto& s) { return !s.value("running", true); }));
  EXPECT_FALSE(service.Status().value("commandError", std::string()).empty());
  EXPECT_FALSE(service.Send({{"cmd", "scan"}}, &error));
  EXPECT_FALSE(error.empty());
}

TEST_F(StationPipe, WritesWholeLinesInOrderAndDeliversExit) {
  service.SetConfig({{"manage", true}});
  ASSERT_TRUE(Start("echo"));
  ASSERT_TRUE(Wait([](const auto& s) { return s.contains("received") && s.at("received").value("manage", false); }));
  std::string error;
  const nlohmann::json large = {{"cmd", "power"}, {"padding", std::string(60000, 'x')}};
  ASSERT_TRUE(service.Send(large, &error));
  ASSERT_TRUE(Wait([&](const auto& s) { return s.contains("received") && s.at("received") == large; }));
  service.Stop("standby");
  const auto last = service.Status();
  EXPECT_EQ(last.at("received").at("state"), "standby");
}
}  // namespace
