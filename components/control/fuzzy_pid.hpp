#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

namespace control {

class FuzzyPID final {
public:
    enum FuzzyLevel {
        NB = 0,
        NM = 1,
        NS = 2,
        ZO = 3,
        PS = 4,
        PM = 5,
        PB = 6
    };

    FuzzyPID(double kp_base, double ki_base, double kd_base,
             double ke, double kec,
             double kup, double kui, double kud) noexcept
        : kp_base_(kp_base)
        , ki_base_(ki_base)
        , kd_base_(kd_base)
        , ke_(ke)
        , kec_(kec)
        , kup_(kup)
        , kui_(kui)
        , kud_(kud) {
        reset();
    }

    FuzzyPID& reset() noexcept {
        last_err_ = nan;
        err_integral_ = 0.0;
        return *this;
    }

    FuzzyPID& set_base_pid(double kp, double ki, double kd) noexcept {
        kp_base_ = kp;
        ki_base_ = ki;
        kd_base_ = kd;
        return *this;
    }

    FuzzyPID& set_fuzzy_params(double ke, double kec, double kup, double kui, double kud) noexcept {
        ke_ = ke;
        kec_ = kec;
        kup_ = kup;
        kui_ = kui;
        kud_ = kud;
        return *this;
    }

    FuzzyPID& set_limits(double integral_min, double integral_max,
                         double output_min, double output_max, double dead_zone) noexcept {
        integral_min_ = integral_min;
        integral_max_ = integral_max;
        output_min_ = output_min;
        output_max_ = output_max;
        dead_zone_ = dead_zone;
        return *this;
    }

    double update(double error) noexcept {
        if (!std::isfinite(error)) {
            return 0.0;
        }

        const double error_change = std::isnan(last_err_) ? 0.0 : (error - last_err_);
        last_err_ = error;

        const auto mu_e = fuzzyfy(ke_ * error);
        const auto mu_ec = fuzzyfy(kec_ * error_change);

        const double d_kp = defuzzy(mu_e, mu_ec, rule_kp_) * kup_;
        const double d_ki = defuzzy(mu_e, mu_ec, rule_ki_) * kui_;
        const double d_kd = defuzzy(mu_e, mu_ec, rule_kd_) * kud_;

        const double kp = std::max(0.0, kp_base_ + d_kp);
        const double ki = std::max(0.0, ki_base_ + d_ki);
        const double kd = std::max(0.0, kd_base_ + d_kd);

        if (error > integral_split_min_ && error < integral_split_max_) {
            err_integral_ = std::clamp(err_integral_ + error, integral_min_, integral_max_);
        } else {
            err_integral_ = 0.0;
        }

        double out = kp * error + ki * err_integral_ + kd * error_change;
        if (std::abs(out) < dead_zone_) {
            out = 0.0;
        }
        return std::clamp(out, output_min_, output_max_);
    }

    double kp_base_, ki_base_, kd_base_;
    double ke_, kec_;
    double kup_, kui_, kud_;
    double integral_min_ = -inf, integral_max_ = inf;
    double integral_split_min_ = -inf, integral_split_max_ = inf;
    double output_min_ = -inf, output_max_ = inf;
    double dead_zone_ = 0.0;

private:
    static constexpr double inf = std::numeric_limits<double>::infinity();
    static constexpr double nan = std::numeric_limits<double>::quiet_NaN();

    double last_err_ = nan;
    double err_integral_ = 0.0;

    static constexpr std::array<double, 7> centers_ = {-3.0, -2.0, -1.0, 0.0, 1.0, 2.0, 3.0};
    using RuleTable = std::array<std::array<int, 7>, 7>;

    static constexpr RuleTable rule_kp_ = {{
        {{PB, PB, PM, PM, PS, ZO, ZO}},
        {{PB, PB, PM, PS, PS, ZO, NS}},
        {{PM, PM, PM, PS, ZO, NS, NS}},
        {{PM, PM, PS, ZO, NS, NM, NM}},
        {{PS, PS, ZO, NS, NS, NM, NM}},
        {{PS, ZO, NS, NM, NM, NM, NB}},
        {{ZO, ZO, NM, NM, NM, NB, NB}}
    }};

    static constexpr RuleTable rule_ki_ = {{
        {{NB, NB, NM, NM, NS, ZO, ZO}},
        {{NB, NB, NM, NS, NS, ZO, ZO}},
        {{NM, NM, NS, NS, ZO, PS, PS}},
        {{NM, NS, NS, ZO, PS, PS, PM}},
        {{NS, NS, ZO, PS, PS, PM, PM}},
        {{ZO, ZO, PS, PS, PM, PB, PB}},
        {{ZO, ZO, PS, PM, PM, PB, PB}}
    }};

    static constexpr RuleTable rule_kd_ = {{
        {{PS, NS, NB, NB, NB, NM, PS}},
        {{PS, NS, NB, NM, NM, NS, ZO}},
        {{ZO, NS, NM, NM, NS, NS, ZO}},
        {{ZO, NS, NS, NS, NS, NS, ZO}},
        {{ZO, ZO, ZO, ZO, ZO, ZO, ZO}},
        {{PB, NS, PS, PS, PS, PS, PB}},
        {{PB, PM, PM, PM, PS, PS, PB}}
    }};

    static std::array<double, 7> fuzzyfy(double x) noexcept {
        x = std::clamp(x, -3.0, 3.0);
        std::array<double, 7> mu{};
        for (std::size_t i = 0; i < 7U; ++i) {
            const double distance = std::abs(x - centers_[i]);
            mu[i] = std::max(0.0, 1.0 - distance);
        }
        return mu;
    }

    static double defuzzy(const std::array<double, 7>& mu_e,
                          const std::array<double, 7>& mu_ec,
                          const RuleTable& rule_table) noexcept {
        double numerator = 0.0;
        double denominator = 0.0;
        for (std::size_t i = 0; i < 7U; ++i) {
            for (std::size_t j = 0; j < 7U; ++j) {
                const double weight = std::min(mu_e[i], mu_ec[j]);
                const auto level = static_cast<std::size_t>(rule_table[i][j]);
                numerator += weight * centers_[level];
                denominator += weight;
            }
        }
        return denominator != 0.0 ? (numerator / denominator) : 0.0;
    }
};

} // namespace control
