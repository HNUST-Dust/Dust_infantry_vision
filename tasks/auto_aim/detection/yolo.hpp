#ifndef AUTO_AIM__YOLO_HPP
#define AUTO_AIM__YOLO_HPP

#include <list>
#include <memory>
#include <optional>
#include <opencv2/core.hpp>
#include <string>
#include <vector>

#include "tasks/auto_aim/model/armor.hpp"
#include "net_detector.hpp"

namespace tools
{
class YamlConfig;
}

namespace auto_aim
{
class YOLOBase
{
public:
  virtual ~YOLOBase() = default;
  virtual std::list<Armor> postprocess(NetDetector::Result & result, int frame_count,
                                       std::optional<cv::Rect> light_roi = std::nullopt) = 0;
};

struct YoloConfig;

class YOLO
{
public:
  YOLO(const std::string & config_path, bool debug = true);
  YOLO(const YoloConfig & config, bool debug = true);

  // Offline/test-only synchronous convenience interface: submits to NetDetector and
  // immediately waits for the result. Production pipelines must use
  // MultiThreadDetector (or try_start_async + postprocess) for real async throughput.
  std::list<Armor> detect(const cv::Mat & img, int frame_count = -1,
                          std::optional<cv::Rect> roi_override = std::nullopt,
                          std::optional<cv::Rect> light_roi = std::nullopt);

  NetDetector::PreparedInput prepare_input(const cv::Mat & img, NetDetector::InputBuffer & buffer,
                                           std::optional<cv::Rect> roi_override = std::nullopt,
                                           bool clone_source = true) const;

  // Returns no request when the bounded request pool is busy, so callers can drop stale frames.
  NetDetector::TicketPtr try_start_async(const cv::Mat & img,
                                         std::optional<cv::Rect> roi_override = std::nullopt,
                                         bool clone_source = true);

  NetDetector::TicketPtr try_start_async(NetDetector::PreparedInput & prepared);

  std::list<Armor> postprocess(const NetDetector::TicketPtr & ticket, int frame_count = -1,
                               std::optional<cv::Rect> light_roi = std::nullopt,
                               double * wait_ms = nullptr);

  cv::Mat source(const NetDetector::TicketPtr & ticket) const;

  bool wait_for_slot(const std::function<bool()> & should_stop) const;
  void notify_slot_waiters() const noexcept;

  std::size_t request_capacity() const;

private:
  NetDetector net_detector_;
  std::unique_ptr<YOLOBase> yolo_;
};

inline std::vector<YOLO> create_yolos(const std::string & config_path, int number, bool debug)
{
  std::vector<YOLO> yolos;
  for (int i = 0; i < number; i++) {
    yolos.push_back(YOLO(config_path, debug));
  }
  return yolos;
}

}  // namespace auto_aim

#endif  // AUTO_AIM__YOLO_HPP
