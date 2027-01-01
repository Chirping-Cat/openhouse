// Exercise the real process pipes without a Bluetooth adapter or a running SteamVR.
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <iostream>
#include <string>
#include <thread>
#ifdef _WIN32
#include <windows.h>
#else
#include <unistd.h>
#endif

int main() {
  const char* env = std::getenv("LH_TEST_HELPER");
  const std::string mode = env ? env : "";
  if (mode == "closed") {
#ifdef _WIN32
    CloseHandle(GetStdHandle(STD_INPUT_HANDLE));
#else
    close(STDIN_FILENO);
#endif
  }
  std::cout << R"({"type":"status","ready":true})" << std::endl;
  if (mode == "blocked" || mode == "closed") {
    std::this_thread::sleep_for(std::chrono::seconds(5));   // never read, even on exit
    return 0;
  }
  std::string line;
  while (std::getline(std::cin, line)) {
    std::cout << R"({"type":"status","ready":true,"received":)" << line << "}" << std::endl;
    if (line.find("\"exit\"") != std::string::npos) break;
  }
}
