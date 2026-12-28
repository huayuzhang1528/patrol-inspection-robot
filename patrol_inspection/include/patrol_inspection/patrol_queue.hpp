#pragma once
#include <cstddef>
#include <deque>
#include <optional>
#include <vector>

namespace patrol_inspection {

/**
 * @brief Decides which checkpoint comes next. Knows nothing about ROS.
 *
 * Checkpoints are visited in order. One that cannot be reached moves to the back of
 * the queue, so the rest of the patrol goes on and whatever was in the way has time to
 * leave. It is given up after max_attempts drives.
 */
class PatrolQueue {
  public:
    PatrolQueue(std::size_t checkpoint_count, int max_attempts)
        : attempts_(checkpoint_count, 0), max_attempts_{max_attempts < 1 ? 1 : max_attempts} {
        for (std::size_t i{0}; i < checkpoint_count; ++i) {
            queue_.push_back(i);
        }
    }

    /// Index of the checkpoint to visit now, or nothing when the patrol is over.
    [[nodiscard]] std::optional<std::size_t> current() const {
        return queue_.empty() ? std::nullopt : std::optional{queue_.front()};
    }

    /// Drives to this checkpoint that ended, successful or not. A paused drive does not count.
    [[nodiscard]] int attempts(std::size_t index) const { return attempts_.at(index); }

    /// The current checkpoint was reached.
    void reached() {
        if (!queue_.empty()) {
            ++attempts_[queue_.front()];
            queue_.pop_front();
        }
    }

    /// The drive failed. Returns true when the checkpoint will be tried again later.
    bool failed() {
        if (queue_.empty()) {
            return false;
        }
        const std::size_t index{queue_.front()};
        queue_.pop_front();
        if (++attempts_[index] >= max_attempts_) {
            return false;
        }
        queue_.push_back(index);
        return true;
    }

  private:
    std::deque<std::size_t> queue_{};
    std::vector<int> attempts_{};
    int max_attempts_{1};
};

} // namespace patrol_inspection
