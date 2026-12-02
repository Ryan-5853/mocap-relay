#pragma once

#include <chrono>
#include <deque>
#include <mutex>

namespace mocap {

class RateWindow {
public:
    using Clock = std::chrono::steady_clock;

    void record(Clock::time_point now = Clock::now())
    {
        std::lock_guard lock(mutex_);
        trim(now);
        samples_.push_back(now);
    }

    double hertz(Clock::time_point now = Clock::now()) const
    {
        std::lock_guard lock(mutex_);
        trim(now);
        if (samples_.size() < 2) {
            return 0;
        }
        const double seconds =
            std::chrono::duration<double>(samples_.back() - samples_.front()).count();
        return seconds > 0 ? static_cast<double>(samples_.size() - 1) / seconds : 0;
    }

private:
    void trim(Clock::time_point now) const
    {
        const auto earliest = now - std::chrono::seconds(1);
        while (!samples_.empty() && samples_.front() < earliest) {
            samples_.pop_front();
        }
    }

    mutable std::mutex mutex_;
    mutable std::deque<Clock::time_point> samples_;
};

} // namespace mocap
