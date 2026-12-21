#pragma once

#include <algorithm>
#include <cmath>
#include <limits>

namespace control {

class PidCalculator final {
public:
    PidCalculator() noexcept { reset(); }

    PidCalculator(double kp_val, double ki_val, double kd_val) noexcept
        : kp(kp_val)
        , ki(ki_val)
        , kd(kd_val) {
        reset();
    }

    void reset() noexcept {
        last_err_ = nan;
        err_integral_ = 0.0;
    }

    void set_pid(double kp_val, double ki_val, double kd_val) noexcept {
        kp = kp_val;
        ki = ki_val;
        kd = kd_val;
    }

    double update(double err) noexcept {
        if (!std::isfinite(err)) {
            return nan;
        }

        if (std::abs(err) < dead_zone) {
            err = 0.0;
        }

        double out = kp * err;

        if (err < integral_split_max && err > integral_split_min) {
            out += ki * err_integral_;
            err_integral_ = std::clamp(err_integral_ + err, integral_min, integral_max);
        } else {
            err_integral_ = 0.0;
        }

        if (!std::isnan(last_err_)) {
            out += kd * (err - last_err_);
        }
        last_err_ = err;

        return std::clamp(out, output_min, output_max);
    }

    double kp{0.0};
    double ki{0.0};
    double kd{0.0};
    double integral_min = -inf, integral_max = inf;
    double integral_split_min = -inf, integral_split_max = inf;
    double output_min = -inf, output_max = inf;
    double dead_zone = 0.0;

private:
    static constexpr double inf = std::numeric_limits<double>::infinity();
    static constexpr double nan = std::numeric_limits<double>::quiet_NaN();

    double last_err_{nan};
    double err_integral_{0.0};
};

} // namespace control
