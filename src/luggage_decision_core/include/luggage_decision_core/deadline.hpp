#pragma once
#include <chrono>
#include <functional>
#include <stdexcept>
#include <thread>
#include <vector>
#include <atomic>
#include <cmath>

namespace luggage_decision_core {
// A request owns one absolute clock. Worker cleanup precedes external certification.
class DeadlineOwner {
 public:
  using Clock = std::function<double()>;
  explicit DeadlineOwner(double certification_reserve_s, double response_reserve_s,
                         Clock clock = steady_seconds, double request_start_s = NAN)
      : clock_(std::move(clock)), start_(std::isnan(request_start_s)?clock_():request_start_s),
        certification_reserve_(certification_reserve_s), response_reserve_(response_reserve_s) {
    if (!std::isfinite(certification_reserve_s) || !std::isfinite(response_reserve_s) ||
        certification_reserve_s <= 0. || response_reserve_s <= 0. ||
        certification_reserve_s+response_reserve_s >= 10. || !std::isfinite(start_) || start_>clock_())
      throw std::invalid_argument("INVALID_DEADLINE_RESERVE");
  }
  ~DeadlineOwner() { stop_workers(); }
  DeadlineOwner(const DeadlineOwner&) = delete;
  DeadlineOwner& operator=(const DeadlineOwner&) = delete;
  static double steady_seconds() {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
  }
  double elapsed() const { return clock_()-start_; }
  double remaining() const { return std::max(0., 10.-elapsed()); }
  double search_cutoff() const { return start_+10.-certification_reserve_-response_reserve_; }
  bool search_allowed() const {
    return !stop_.load() && remaining() > certification_reserve_+response_reserve_;
  }
  void add_worker(std::function<void(const std::atomic<bool>&)> body) {
    if (!search_allowed() || workers_.size() >= 2) throw std::runtime_error("SEARCH_WORKER_LIMIT");
    workers_.emplace_back([this, body=std::move(body)] { body(stop_); });
  }
  void stop_workers() {
    stop_.store(true);
    for (auto& worker : workers_) if (worker.joinable()) worker.join();
    workers_.clear();
  }
  double begin_certification() {
    stop_workers();
    return std::max(0., remaining()-response_reserve_);
  }
  bool may_accept_certificate(bool valid) const {
    return valid && workers_.empty() && remaining() > response_reserve_;
  }
  bool may_return_ready(bool certified) const { return certified && remaining() > 0.; }
  std::size_t worker_count() const { return workers_.size(); }
  void charge(std::size_t bytes) {
    if (bytes > memory_cap_-memory_bytes_) throw std::runtime_error("SEARCH_MEMORY_CAP");
    memory_bytes_ += bytes;
    memory_peak_=std::max(memory_peak_,memory_bytes_);
  }
  void release(std::size_t bytes) {
    if (bytes > memory_bytes_) throw std::logic_error("MEMORY_ACCOUNT_UNDERFLOW");
    memory_bytes_ -= bytes;
  }
  std::size_t memory_bytes() const { return memory_bytes_; }
  std::size_t memory_peak() const { return memory_peak_; }
 private:
  Clock clock_;
  double start_, certification_reserve_, response_reserve_;
  std::atomic<bool> stop_{false};
  std::vector<std::thread> workers_;
  std::size_t memory_bytes_ = 0;
  std::size_t memory_peak_ = 0;
  static constexpr std::size_t memory_cap_ = 2147483648ULL;
};
class MemoryReservation {
 public:
  MemoryReservation(DeadlineOwner& owner,std::size_t bytes):owner_(owner),bytes_(bytes){owner_.charge(bytes_);}
  ~MemoryReservation(){owner_.release(bytes_);}
  MemoryReservation(const MemoryReservation&)=delete;
  MemoryReservation& operator=(const MemoryReservation&)=delete;
 private:
  DeadlineOwner& owner_;
  std::size_t bytes_;
};
}  // namespace luggage_decision_core
