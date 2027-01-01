#include <cassert>
#include <chrono>
#include <thread>

#include "tools/concurrency/wakeup_signal.hpp"

using namespace std::chrono_literals;

int main()
{
  // 1. Timeout returns false without advancing seen_version.
  {
    tools::WakeupSignal signal;
    uint64_t seen = signal.version();
    const auto start = std::chrono::steady_clock::now();
    const bool woken = signal.wait_until(start + 15ms, seen);
    assert(!woken);
    assert(seen == 0);
  }

  // 2. Notification prior to wait_until is never lost and returns immediately.
  {
    tools::WakeupSignal signal;
    uint64_t seen = signal.version();
    signal.notify();
    const auto start = std::chrono::steady_clock::now();
    const bool woken = signal.wait_until(start + 500ms, seen);
    const auto elapsed = std::chrono::steady_clock::now() - start;
    assert(woken);
    assert(seen == 1);
    assert(elapsed < 100ms);
  }

  // 3. Cross-thread notification wakes wait_until well before deadline.
  {
    tools::WakeupSignal signal;
    uint64_t seen = signal.version();
    std::thread producer([&]() {
      std::this_thread::sleep_for(10ms);
      signal.notify();
    });
    const auto start = std::chrono::steady_clock::now();
    const bool woken = signal.wait_until(start + 500ms, seen);
    const auto elapsed = std::chrono::steady_clock::now() - start;
    producer.join();
    assert(woken);
    assert(seen == 1);
    assert(elapsed < 200ms);
  }

  // 4. stop() wakes wait_until immediately and returns false.
  {
    tools::WakeupSignal signal;
    uint64_t seen = signal.version();
    std::thread stopper([&]() {
      std::this_thread::sleep_for(10ms);
      signal.stop();
    });
    const auto start = std::chrono::steady_clock::now();
    const bool woken = signal.wait_until(start + 500ms, seen);
    const auto elapsed = std::chrono::steady_clock::now() - start;
    stopper.join();
    assert(!woken);
    assert(elapsed < 200ms);
  }

  return 0;
}
