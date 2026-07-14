// Bounded delivery primitives for live sources (M8b).
//
// Two consumer paths with different loss rules
// (docs/architecture/live_source_architecture.md §6):
//
//   * BoundedDeliveryQueue — the loss-sensitive RECORDING path. Fixed
//     capacity, reject-newest when full, non-blocking producer,
//     deterministic FIFO consumption. Every rejection is counted; nothing
//     is lost silently.
//   * LatestValueSlot — the lossy PREVIEW / ADVISORY seam. Retains only the
//     latest pending value; replacements are normal, harmless, and counted.
//     It can never backpressure the recording path.
//
// These are plain synchronized containers, not a streaming framework. Both
// are safe for one producer and one consumer thread (and tolerate more).
// Future advisory consumers (capture-time quality hints) attach through a
// LatestValueSlot instance of their own; they never read the recording
// queue and never produce calibration artifacts.

#pragma once

#include <condition_variable>
#include <cstdint>
#include <deque>
#include <mutex>
#include <optional>
#include <utility>

namespace mscal::sources::live_common {

// Loss-sensitive bounded FIFO. Producer never blocks: when the queue is
// full the incoming item is rejected ("reject newest") and counted, keeping
// the already-queued contiguous history intact — the M8a recording policy.
template <typename T>
class BoundedDeliveryQueue {
 public:
  explicit BoundedDeliveryQueue(std::size_t capacity)
      : capacity_{capacity == 0 ? 1 : capacity} {}

  BoundedDeliveryQueue(const BoundedDeliveryQueue&)            = delete;
  BoundedDeliveryQueue& operator=(const BoundedDeliveryQueue&) = delete;

  // Non-blocking. Returns false (and counts the cause) when the queue is
  // full or closed; the caller decides how to surface the rejection.
  bool try_push(T value) {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (closed_) {
        ++closed_rejected_;
        return false;
      }
      if (items_.size() >= capacity_) {
        ++overflow_rejected_;
        return false;
      }
      items_.push_back(std::move(value));
      ++pushed_;
    }
    cv_.notify_one();
    return true;
  }

  // Non-blocking pop in FIFO order.
  std::optional<T> try_pop() {
    std::lock_guard<std::mutex> lock(mutex_);
    if (items_.empty()) return std::nullopt;
    std::optional<T> out{std::move(items_.front())};
    items_.pop_front();
    return out;
  }

  // Blocking pop for a dedicated consumer thread. Returns false once the
  // queue is closed AND drained; remaining items are always delivered.
  bool wait_and_pop(T& out) {
    std::unique_lock<std::mutex> lock(mutex_);
    cv_.wait(lock, [this] { return closed_ || !items_.empty(); });
    if (items_.empty()) return false;
    out = std::move(items_.front());
    items_.pop_front();
    return true;
  }

  // Idempotent. Wakes blocked consumers; further pushes are rejected and
  // counted separately from overflow.
  void close() {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      closed_ = true;
    }
    cv_.notify_all();
  }

  bool closed() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return closed_;
  }

  std::size_t size() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return items_.size();
  }

  std::size_t capacity() const noexcept { return capacity_; }

  std::uint64_t pushed_count() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return pushed_;
  }

  std::uint64_t overflow_rejected_count() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return overflow_rejected_;
  }

  std::uint64_t closed_rejected_count() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return closed_rejected_;
  }

 private:
  const std::size_t       capacity_;
  mutable std::mutex      mutex_;
  std::condition_variable cv_;
  std::deque<T>           items_;
  bool                    closed_{false};
  std::uint64_t           pushed_{0};
  std::uint64_t           overflow_rejected_{0};
  std::uint64_t           closed_rejected_{0};
};

// Lossy latest-value seam for preview/advisory consumers. publish() never
// blocks and never fails; replacing a pending value is counted, visible
// loss — not an error.
template <typename T>
class LatestValueSlot {
 public:
  LatestValueSlot() = default;

  LatestValueSlot(const LatestValueSlot&)            = delete;
  LatestValueSlot& operator=(const LatestValueSlot&) = delete;

  void publish(T value) {
    std::lock_guard<std::mutex> lock(mutex_);
    if (value_.has_value()) ++replaced_;
    value_ = std::move(value);
    ++published_;
  }

  // Consumes the pending value, if any.
  std::optional<T> take() {
    std::lock_guard<std::mutex> lock(mutex_);
    std::optional<T> out = std::move(value_);
    value_.reset();
    return out;
  }

  bool has_value() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return value_.has_value();
  }

  std::uint64_t published_count() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return published_;
  }

  std::uint64_t replaced_count() const {
    std::lock_guard<std::mutex> lock(mutex_);
    return replaced_;
  }

 private:
  mutable std::mutex mutex_;
  std::optional<T>   value_;
  std::uint64_t      published_{0};
  std::uint64_t      replaced_{0};
};

}  // namespace mscal::sources::live_common
