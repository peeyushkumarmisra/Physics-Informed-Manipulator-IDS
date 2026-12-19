/**
 * @file limit_selection.hpp
 * What:  Chooses alarm limits from a false-alarm budget. Instead of a hand-tuned threshold, the
 *        limit is the value that gives the target number of false alarms per hour on pure noise for
 *        this exact detector (time constants, debounce, hysteresis).
 * Core:  StatisticKind, AlarmModel, falseAlarmRatesPerHour, selectLimit
 * Shell: none
 */

#pragma once

#include <cstdint>
#include <vector>

#include "ids_core/params.hpp"

namespace ids_core {

/** Which statistic a limit is for: the fast difference or the slow average. */
// TYPED
enum class StatisticKind { kDifference, kSlow };

/** The averages and detector rules a limit is simulated for. */
// TYPED
struct AlarmModel {
    double rate_hz = params::config::nominal_rate_hz;
    double tau_fast = params::config::tau_fast_s;
    double tau_slow = params::config::tau_slow_s;
    int debounce = params::config::debounce;
    int clear_count = params::config::clear_count;
    double hysteresis = params::config::hysteresis;
    StatisticKind kind = StatisticKind::kDifference;
};

/**
 * Purpose:    Monte Carlo false-alarm rate: simulates white noise through the two averages and the
 *             detector rules and counts alarm episodes for each limit, after letting the averages
 *             settle.
 * Input:      model AlarmModel; limits vector of double; hours double simulated; seed uint64.
 * Output:     vector of double, alarms per hour for each limit.
 * Complexity: O(hours * rate * limits).
 * Hazards:    The same seed always gives the same rates.
 */
std::vector<double> falseAlarmRatesPerHour(const AlarmModel& model,
                                           const std::vector<double>& limits, double hours,
                                           std::uint64_t seed);

/**
 * Purpose:    The limit that meets a target false-alarm rate: interpolates log rate between the two
 *             limits that bracket the target, or, for budgets too small to observe in the simulated
 *             hours, fits log rate against limit^2 (the Gaussian tail) and extrapolates.
 * Input:      model AlarmModel; target_per_hour double; hours double; seed uint64.
 * Output:     double limit.
 * Complexity: O(hours * rate * limits).
 * Hazards:    Fixed seeds make the result repeatable, which is why limits are identical across
 *             calibrations.
 */
double selectLimit(const AlarmModel& model, double target_per_hour, double hours,
                   std::uint64_t seed);

}  // namespace ids_core
