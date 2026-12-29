#pragma once
#include <chrono>
#include <cstdint>

namespace climate_sensor {

/// The clock of the simulated board: starts at 1970 and runs too fast or too slow, like a crystal.
class BoardClock {
  public:
    explicit BoardClock(double crystal_error_ppm) : crystal_error_{crystal_error_ppm * 1e-6} {}

    std::int64_t now_ns() const {
        const std::chrono::duration<double, std::nano> passed{Steady::now() - since_};
        return base_ns_
               + static_cast<std::int64_t>(passed.count() * (1.0 + crystal_error_ + correction_));
    }
    void step(std::int64_t step_ns) { base_ns_ += step_ns; }
    void set_rate(std::int32_t ppb) {
        const auto now{Steady::now()};
        base_ns_ = now_ns();
        since_ = now;
        correction_ = ppb * 1e-9;
    }

  private:
    using Steady = std::chrono::steady_clock;
    double crystal_error_;
    double correction_{0.0};
    std::int64_t base_ns_{0};
    Steady::time_point since_{Steady::now()};
};

} // namespace climate_sensor
