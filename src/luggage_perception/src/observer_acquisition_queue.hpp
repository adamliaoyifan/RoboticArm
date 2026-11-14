#pragma once
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <chrono>
#include <cstddef>
#include <deque>
#include <functional>
#include <string>
#include <utility>

// One sensor lane, owned only by the node's serialized executor. A delayed TF
// may release the ORIGINAL cloud; expiry/overflow never manufactures a ray.
class ObserverAcquisitionQueue {
public:
  using Cloud = sensor_msgs::msg::PointCloud2;
  using Clock = std::chrono::steady_clock;
  // Empty reason means every acquisition-time transform is available.
  using Readiness = std::function<std::string(const Cloud&)>;
  using Consume = std::function<void(const Cloud&, double)>;
  using Refuse = std::function<void(const Cloud&, const std::string&, double)>;

  ObserverAcquisitionQueue(double timeout_s, size_t count_limit, size_t byte_limit,
                           Readiness ready, Consume consume, Refuse refuse)
      : timeout_(std::chrono::duration<double>(timeout_s)),
        count_limit_(count_limit), byte_limit_(byte_limit),
        ready_(std::move(ready)), consume_(std::move(consume)), refuse_(std::move(refuse)) {}

  void submit(Cloud::ConstSharedPtr input) {
    poll();
    if (input->data.size() > byte_limit_) {
      refuse_(*input, "TF_QUEUE_BYTE_LIMIT", 0.);
      return;
    }
    while (!pending_.empty() && (pending_.size() >= count_limit_ ||
                                 bytes_ + input->data.size() > byte_limit_)) {
      const auto reason = pending_.size() >= count_limit_ ?
          "TF_QUEUE_FULL" : "TF_QUEUE_BYTE_LIMIT";
      discard_front(reason, Clock::now());
    }
    bytes_ += input->data.size();
    pending_.push_back(Pending{std::move(input), Clock::now(), ""});
    poll();
  }

  void poll() {
    while (!pending_.empty()) {
      const auto now = Clock::now();
      auto& next = pending_.front();
      if (now - next.arrived >= timeout_) {
        discard_front("TF_WAIT_TIMEOUT", now);
        continue;
      }
      next.wait_reason = ready_(*next.input);
      if (!next.wait_reason.empty()) return;  // FIFO within this sensor only.
      auto input = next.input;
      const auto wait_ms = elapsed_ms(next, now);
      bytes_ -= input->data.size();
      pending_.pop_front();
      consume_(*input, wait_ms);
    }
  }

private:
  struct Pending {
    Cloud::ConstSharedPtr input;
    Clock::time_point arrived;
    std::string wait_reason;
  };
  static double elapsed_ms(const Pending& value, Clock::time_point now) {
    return std::chrono::duration<double, std::milli>(now - value.arrived).count();
  }
  void discard_front(const std::string& reason, Clock::time_point now) {
    auto next = std::move(pending_.front());
    bytes_ -= next.input->data.size();
    pending_.pop_front();
    refuse_(*next.input, reason + (next.wait_reason.empty() ? "" : ": " + next.wait_reason),
            elapsed_ms(next, now));
  }
  std::chrono::duration<double> timeout_;
  size_t count_limit_, byte_limit_, bytes_ = 0;
  Readiness ready_;
  Consume consume_;
  Refuse refuse_;
  std::deque<Pending> pending_;
};
