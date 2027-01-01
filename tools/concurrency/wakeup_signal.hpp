#ifndef TOOLS__WAKEUP_SIGNAL_HPP
#define TOOLS__WAKEUP_SIGNAL_HPP

#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <mutex>

namespace tools
{
// Monotonic versioned wakeup primitive for threads that react immediately to new
// snapshots while still falling back to a periodic deadline when no event arrives.
class WakeupSignal
{
public:
  void notify()
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      ++version_;
    }
    cv_.notify_one();
  }

  void stop()
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      stopped_ = true;
    }
    cv_.notify_all();
  }

  uint64_t version() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return version_;
  }

  // Waits until a new event arrives, stop() is called, or deadline expires.
  // Returns true iff woken by a new event (not timeout or stop).
  bool wait_until(std::chrono::steady_clock::time_point deadline, uint64_t & seen_version)
  {
    std::unique_lock<std::mutex> lock(mutex_);
    cv_.wait_until(
      lock, deadline, [this, seen_version] { return stopped_ || version_ != seen_version; });
    const bool woken_by_event = !stopped_ && version_ != seen_version;
    seen_version = version_;
    return woken_by_event;
  }

private:
  mutable std::mutex mutex_;
  std::condition_variable cv_;
  uint64_t version_ = 0;
  bool stopped_ = false;
};

}  // namespace tools

#endif  // TOOLS__WAKEUP_SIGNAL_HPP
