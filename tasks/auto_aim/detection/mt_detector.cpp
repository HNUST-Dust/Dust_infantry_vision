#include "mt_detector.hpp"

#include "tools/runtime/yaml_config.hpp"
#include "yolov5.hpp"

#include <exception>
#include <utility>

#include "tools/diagnostics/logger.hpp"

namespace auto_aim
{
namespace multithread
{

MultiThreadDetector::MultiThreadDetector(const std::string & config_path, bool keep_source)
    : MultiThreadDetector(YoloConfig::parse(tools::YamlConfig(config_path)), keep_source)
{
}

MultiThreadDetector::MultiThreadDetector(const YoloConfig & config, bool keep_source)
    : yolo_(config, false), keep_source_(keep_source), delivery_(2 * yolo_.request_capacity(), 1),
      worker_(&MultiThreadDetector::worker_loop, this),
      dispatcher_(&MultiThreadDetector::dispatch_loop, this)
{
  tools::logger()->info(
    "[MultiThreadDetector] initialized with {} asynchronous requests, event capacity {}, and a "
    "latest-frame cache",
    yolo_.request_capacity(), 2 * yolo_.request_capacity());
}

MultiThreadDetector::~MultiThreadDetector()
{
  close();
  join();
}

SubmitResult MultiThreadDetector::submit(cv::Mat image,
                                         std::chrono::steady_clock::time_point timestamp,
                                         const cv::Rect & net_roi,
                                         std::optional<cv::Rect> light_roi,
                                         std::optional<Eigen::Quaterniond> q, double capture_ms)
{
  if (!accepting_.load())
    return {SubmitStatus::closed, 0};

  const auto started = std::chrono::steady_clock::now();
  // Pre-resize in parallel with active GPU inference using a recycled staging buffer.
  std::optional<NetDetector::PreparedInput> prepared;
  if (!image.empty()) {
    NetDetector::InputBuffer staging;
    {
      std::lock_guard<std::mutex> lock(frame_mutex_);
      if (frame_closed_)
        return {SubmitStatus::closed, 0};
      if (!staging_pool_.empty()) {
        staging = std::move(staging_pool_.back());
        staging_pool_.pop_back();
      }
    }
    try {
      prepared = yolo_.prepare_input(image, staging, net_roi, false);
    } catch (...) {
      // Leave prepared empty so dispatch_loop surfaces the error via skipped_error.
      if (!staging.data.empty()) {
        std::lock_guard<std::mutex> lock(frame_mutex_);
        if (staging_pool_.size() < 4)
          staging_pool_.push_back(std::move(staging));
      }
    }
  }

  CapturedFrame frame{std::move(image), std::move(prepared), timestamp, net_roi, light_roi,
                      std::move(q),     capture_ms};
  {
    std::lock_guard<std::mutex> lock(frame_mutex_);
    if (frame_closed_)
      return {SubmitStatus::closed, 0};
    frame.submit_ms =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - started).count();
    if (latest_frame_) {
      dropped_overwritten_.fetch_add(1);
      if (latest_frame_->prepared && !latest_frame_->prepared->input_buf.data.empty() &&
          staging_pool_.size() < 4) {
        staging_pool_.push_back(std::move(latest_frame_->prepared->input_buf));
      }
    }
    latest_frame_ = std::move(frame);
  }
  frame_ready_.notify_one();
  return {SubmitStatus::accepted, 0};
}

std::optional<Detection> MultiThreadDetector::wait_pop()
{
  return pop_delivery(delivery_.wait_pop());
}

std::optional<Detection> MultiThreadDetector::wait_pop_for(std::chrono::milliseconds timeout)
{
  return pop_delivery(delivery_.wait_pop_for(timeout));
}

std::optional<Detection>
MultiThreadDetector::pop_delivery(std::optional<tools::OrderedDelivery<Detection>::Event> event)
{
  if (!event)
    return std::nullopt;
  auto detection = std::move(event->value);
  detection.delivery_ms =
    std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - detection.ready_at)
      .count();
  return detection;
}

void MultiThreadDetector::close()
{
  if (!accepting_.exchange(false))
    return;
  {
    std::lock_guard<std::mutex> lock(frame_mutex_);
    frame_closed_ = true;
    latest_frame_.reset();
  }
  delivery_.close();
  frame_ready_.notify_all();
  yolo_.notify_slot_waiters();
}

void MultiThreadDetector::join()
{
  if (dispatcher_.joinable())
    dispatcher_.join();
  if (worker_.joinable())
    worker_.join();
}

std::size_t MultiThreadDetector::request_capacity() const
{
  return yolo_.request_capacity();
}

DetectorDropCounts MultiThreadDetector::drop_counts() const
{
  return {dropped_overwritten_.load(), dropped_result_capacity_.load(), skipped_busy_.load(),
          skipped_empty_.load(), skipped_error_.load()};
}

Detection MultiThreadDetector::skipped_detection(uint64_t sequence,
                                                 std::chrono::steady_clock::time_point timestamp,
                                                 const cv::Rect & net_roi,
                                                 std::optional<cv::Rect> light_roi,
                                                 std::optional<Eigen::Quaterniond> q,
                                                 double capture_ms, double submit_ms) const
{
  Detection detection;
  detection.sequence = sequence;
  detection.timestamp = timestamp;
  detection.net_roi = net_roi;
  detection.light_roi = light_roi;
  detection.q = std::move(q);
  detection.capture_ms = capture_ms;
  detection.submit_ms = submit_ms;
  detection.ready_at = std::chrono::steady_clock::now();
  return detection;
}

void MultiThreadDetector::dispatch_loop()
{
  while (true) {
    // Wait for a free inference slot before popping latest_frame_, so newer frames can
    // overwrite stale ones while inference is busy instead of being dropped and idling the device.
    if (!yolo_.wait_for_slot([this] { return !accepting_.load(); }))
      break;

    CapturedFrame frame;
    {
      std::unique_lock<std::mutex> lock(frame_mutex_);
      frame_ready_.wait(lock, [this] { return frame_closed_ || latest_frame_.has_value(); });
      if (frame_closed_)
        break;
      frame = std::move(*latest_frame_);
      latest_frame_.reset();
    }

    const uint64_t sequence = next_sequence_;
    if (!delivery_.reserve(sequence)) {
      if (!delivery_.closed())
        dropped_result_capacity_.fetch_add(1);
      continue;
    }

    if (frame.image.empty()) {
      skipped_empty_.fetch_add(1);
      delivery_.cancel(sequence);
      continue;
    }

    try {
      const auto inference_started = std::chrono::steady_clock::now();
      NetDetector::TicketPtr ticket;
      if (frame.prepared) {
        ticket = yolo_.try_start_async(*frame.prepared);
        if (!frame.prepared->input_buf.data.empty()) {
          std::lock_guard<std::mutex> lock(frame_mutex_);
          if (staging_pool_.size() < 4)
            staging_pool_.push_back(std::move(frame.prepared->input_buf));
        }
      } else {
        ticket = yolo_.try_start_async(frame.image, frame.net_roi, false);
      }
      if (!ticket) {
        skipped_busy_.fetch_add(1);
        delivery_.cancel(sequence);
        continue;
      }

      {
        std::lock_guard<std::mutex> lock(callback_mutex_);
        if (inference_start_callback_)
          inference_start_callback_(inference_started);
      }

      ++next_sequence_;

      Pending pending{};
      pending.sequence = sequence;
      pending.ticket = std::move(ticket);
      pending.timestamp = frame.timestamp;
      pending.net_roi = frame.net_roi;
      pending.light_roi = frame.light_roi;
      pending.q = frame.q;
      pending.capture_ms = frame.capture_ms;
      pending.submit_ms = frame.submit_ms;
      pending.inference_started = inference_started;
      {
        std::lock_guard<std::mutex> lock(pending_mutex_);
        pending_.push_back(std::move(pending));
      }
      pending_ready_.notify_one();
    } catch (const std::exception & e) {
      skipped_error_.fetch_add(1);
      tools::logger()->warn("[MultiThreadDetector] submit failed: {}", e.what());
      ++next_sequence_;
      delivery_.skip(sequence,
                     skipped_detection(sequence, frame.timestamp, frame.net_roi, frame.light_roi,
                                       frame.q, frame.capture_ms, frame.submit_ms));
    } catch (...) {
      skipped_error_.fetch_add(1);
      tools::logger()->warn("[MultiThreadDetector] submit failed with unknown exception");
      ++next_sequence_;
      delivery_.skip(sequence,
                     skipped_detection(sequence, frame.timestamp, frame.net_roi, frame.light_roi,
                                       frame.q, frame.capture_ms, frame.submit_ms));
    }
  }

  {
    std::lock_guard<std::mutex> lock(pending_mutex_);
    pending_closed_ = true;
  }
  pending_ready_.notify_all();
}

void MultiThreadDetector::worker_loop()
{
  while (true) {
    Pending pending;
    {
      std::unique_lock<std::mutex> lock(pending_mutex_);
      pending_ready_.wait(lock, [this] { return pending_closed_ || !pending_.empty(); });
      if (pending_.empty()) {
        if (pending_closed_)
          break;
        continue;
      }
      pending = std::move(pending_.front());
      pending_.pop_front();
    }

    Detection detection;
    detection.sequence = pending.sequence;
    detection.timestamp = pending.timestamp;
    detection.net_roi = pending.net_roi;
    detection.light_roi = pending.light_roi;
    detection.inferred = true;
    detection.q = pending.q;
    detection.capture_ms = pending.capture_ms;
    detection.submit_ms = pending.submit_ms;
    try {
      const auto postprocess_started = std::chrono::steady_clock::now();
      detection.armors =
        yolo_.postprocess(pending.ticket, -1, pending.light_roi, &detection.inference_wait_ms);
      detection.postprocess_ms = std::chrono::duration<double, std::milli>(
                                   std::chrono::steady_clock::now() - postprocess_started)
                                   .count() -
                                 detection.inference_wait_ms;
      if (keep_source_.load())
        detection.source = yolo_.source(pending.ticket);
      // Release the inference slot as soon as postprocessing finishes so dispatch can reuse it.
      pending.ticket.reset();
    } catch (const std::exception & e) {
      pending.ticket.reset();
      detection.inferred = false;
      tools::logger()->warn("[MultiThreadDetector] postprocess failed for sequence {}: {}",
                            pending.sequence, e.what());
    } catch (...) {
      pending.ticket.reset();
      detection.inferred = false;
      tools::logger()->warn("[MultiThreadDetector] postprocess failed for sequence {}",
                            pending.sequence);
    }
    detection.inference_ms = std::chrono::duration<double, std::milli>(
                               std::chrono::steady_clock::now() - pending.inference_started)
                               .count();
    detection.ready_at = std::chrono::steady_clock::now();
    delivery_.complete(pending.sequence, std::move(detection));
  }
}

}  // namespace multithread
}  // namespace auto_aim
