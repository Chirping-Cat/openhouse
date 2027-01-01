// A loadable copy of the transport. The host holds hid_open_path across Stop, destruction
// and release of its library reference. Never enumerate or access real hardware.
#include "usb_transport.hpp"
#include "hid_list.hpp"
#include <hidapi/hidapi.h>
#include <chrono>
#include <future>

namespace {
std::promise<void> entered;
bool (*blockOpen)();
void (*onClose)();
}  // namespace

extern "C" {
hid_device* HID_API_CALL hid_open_path(const char*) {
  entered.set_value();
  return blockOpen() ? reinterpret_cast<hid_device*>(&entered) : nullptr;
}
void HID_API_CALL hid_close(hid_device*) { onClose(); }
int HID_API_CALL hid_init() { return 0; }
hid_device_info* HID_API_CALL hid_enumerate(unsigned short, unsigned short) { return nullptr; }
void HID_API_CALL hid_free_enumeration(hid_device_info*) {}
int HID_API_CALL hid_set_nonblocking(hid_device*, int) { return 0; }
int HID_API_CALL hid_send_feature_report(hid_device*, const unsigned char*, size_t) { return -1; }
int HID_API_CALL hid_get_feature_report(hid_device*, unsigned char*, size_t) { return -1; }
int HID_API_CALL hid_read(hid_device*, unsigned char*, size_t) { return -1; }
int HID_API_CALL hid_write(hid_device*, const unsigned char*, size_t) { return -1; }
const wchar_t* HID_API_CALL hid_error(hid_device*) { return L"fake error"; }
}

namespace lh::usb {
struct UsbTransportTestAccess {
  static bool Open() {
    lh::InputSinkBase sink;
    UsbTransportOptions options;
    options.steamLighthouseConfigDir = ".";
    UsbTransport transport(&sink, options);
    auto started = entered.get_future();
    transport.BeginOpens();
    transport.Enumerate(true, {{"W0", 0x28de, 0x2101, 0, L"WATCHMAN", 0, {}, {}}}, 0);
    return started.wait_for(std::chrono::seconds(2)) == std::future_status::ready;
  }  // destructor calls Stop while hid_open_path is still waiting
};
}  // namespace lh::usb

extern "C"
#ifdef _WIN32
__declspec(dllexport)
#endif
bool StopDuringOpen(bool (*block)(), void (*closed)()) {
  blockOpen = block;
  onClose = closed;
  return lh::usb::UsbTransportTestAccess::Open();
}
