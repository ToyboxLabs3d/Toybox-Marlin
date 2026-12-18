#include "test_serial.h"

#include <src/inc/MarlinConfig.h>

#ifdef __PLAT_LINUX__

#include <atomic>
#include <chrono>
#include <mutex>
#include <thread>

namespace {
  std::mutex g_mtx;
  std::string g_out;
  std::atomic<bool> g_started { false };

  void drain_once() {
    while (usb_serial.transmit_buffer.available()) {
      const char c = (char)usb_serial.transmit_buffer.read();
      std::lock_guard<std::mutex> lk(g_mtx);
      g_out.push_back(c);
    }
  }
}

namespace test_serial {

  void start() {
    if (g_started.exchange(true)) return;
    // Detached on purpose: a Unity assertion longjmps out of the test body, so nothing owned by a
    // test can reliably join the thread; the process exits when the suite is done.
    std::thread([] {
      for (;;) {
        drain_once();
        std::this_thread::sleep_for(std::chrono::microseconds(200));
      }
    }).detach();
  }

  void flush() {
    start();
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (usb_serial.transmit_buffer.available() && std::chrono::steady_clock::now() < deadline)
      std::this_thread::sleep_for(std::chrono::microseconds(200));
    // Let the drainer finish its current pass.
    std::this_thread::sleep_for(std::chrono::milliseconds(5));
  }

  void clear() {
    flush();
    std::lock_guard<std::mutex> lk(g_mtx);
    g_out.clear();
  }

  std::string text() {
    flush();
    std::lock_guard<std::mutex> lk(g_mtx);
    return g_out;
  }

  bool contains(const char *s) { return text().find(s) != std::string::npos; }

}

#else

namespace test_serial {
  void start() {}
  void flush() {}
  void clear() {}
  std::string text() { return std::string(); }
  bool contains(const char *) { return false; }
}

#endif
