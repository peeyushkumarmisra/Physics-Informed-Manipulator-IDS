// =============================================================================
//  limit_selection.hpp - choose alarm limits from a false-alarm budget
// -----------------------------------------------------------------------------
//  Instead of a hand-tuned threshold, the limit is the value that gives the target
//  number of false alarms per hour on pure noise, for this exact detector (time
//  constants, debounce, hysteresis).
// =============================================================================

#pragma once

#include <cstdint>
#include <vector>

#include "ids_core/params.hpp"

namespace ids_core {

enum class StatisticKind { kDifference, kSlow };

struct AlarmModel {
    double rate_hz = params::config::nominal_rate_hz;
    double tau_fast = params::config::tau_fast_s;
    double tau_slow = params::config::tau_slow_s;
    int debounce = params::config::debounce;
    int clear_count = params::config::clear_count;
    double hysteresis = params::config::hysteresis;
    StatisticKind kind = StatisticKind::kDifference;
};

std::vector<double> falseAlarmRatesPerHour(const AlarmModel& model,
                                           const std::vector<double>& limits, double hours,
                                           std::uint64_t seed);

double selectLimit(const AlarmModel& model, double target_per_hour, double hours,
                   std::uint64_t seed);

}  // namespace ids_core
