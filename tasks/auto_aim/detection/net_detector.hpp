#ifndef AUTO_AIM__NET_DETECTOR_HPP
#define AUTO_AIM__NET_DETECTOR_HPP

#include <condition_variable>
#include <cstddef>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <opencv2/core.hpp>
#include <string>
#include <vector>

namespace auto_aim
{

// Owns inference preprocessing and the reusable request/input-buffer pool.
class NetDetector
{
public:
  struct Config
  {
    std::string model_path;
    std::string device;
    int input_width;
    int input_height;
    int infer_request_buffer_num = 2;
    // LATENCY avoids queueing on shared GPUs; THROUGHPUT is for offline benchmarks.
    std::string performance_mode = "LATENCY";
    std::string backend = "openvino";
    int cuda_device = 0;
  };

  struct InputBuffer
  {
    cv::Mat data;
    int last_resized_width = 0;
    int last_resized_height = 0;
  };

  struct PreparedInput
  {
    cv::Mat source;
    InputBuffer input_buf;
    double scale = 1.0;
    cv::Rect roi;
    bool has_roi = false;
  };

  struct Result
  {
    cv::Mat source;
    cv::Mat output;  // Owned FP32 data; remains valid after the ticket is released.
    double scale = 1.0;
    cv::Rect roi;
    bool has_roi = false;
    double wait_ms = 0.0;
  };

private:
  struct Impl;

public:
  class Ticket
  {
  public:
    ~Ticket();

    Ticket(const Ticket &) = delete;
    Ticket & operator=(const Ticket &) = delete;

    const cv::Mat & source() const noexcept
    {
      return source_;
    }

  private:
    friend class NetDetector;

    Ticket(std::shared_ptr<Impl> impl, std::size_t slot_index, cv::Mat source, double scale,
           cv::Rect roi, bool has_roi);

    void release() noexcept;

    std::shared_ptr<Impl> impl_;
    std::size_t slot_index_ = 0;
    cv::Mat source_;
    double scale_ = 1.0;
    cv::Rect roi_;
    bool has_roi_ = false;
    bool completed_ = false;
    bool released_ = false;
  };

  using TicketPtr = std::shared_ptr<Ticket>;

  explicit NetDetector(Config config);

  // Resizes and zero-pads an image into a reusable InputBuffer off the inference critical path.
  PreparedInput prepare_input(const cv::Mat & image, bool clone_source, InputBuffer & buffer,
                              std::optional<cv::Rect> roi_override = std::nullopt) const;

  // Returns no ticket when every request is in flight. Suitable for a low-latency capture loop.
  TicketPtr try_start_async(const cv::Mat & image, bool clone_source,
                            std::optional<cv::Rect> roi_override = std::nullopt);

  // Starts async inference using a pre-resized input by swapping its buffer with a free slot.
  // On success, prepared.input_buf receives the slot's previous buffer for recycling.
  TicketPtr try_start_async(PreparedInput & prepared);

  // Waits for a reusable request when synchronous callers need a result.
  TicketPtr start(const cv::Mat & image, std::optional<cv::Rect> roi_override = std::nullopt);

  // Waits until a request slot is available or should_stop() returns true.
  // Returns true when a slot is available, false if stopped.
  bool wait_for_slot(const std::function<bool()> & should_stop) const;

  void notify_slot_waiters() const noexcept;

  // When copy_output is false, Result::output aliases the slot buffer and is valid only while
  // ticket remains alive.
  Result wait(const TicketPtr & ticket, bool copy_output = true) const;

  std::size_t request_capacity() const;

private:
  TicketPtr start_impl(const cv::Mat & image, bool clone_source, bool wait_for_slot,
                       std::optional<cv::Rect> roi_override);

  std::shared_ptr<Impl> impl_;
};

}  // namespace auto_aim

#endif  // AUTO_AIM__NET_DETECTOR_HPP
