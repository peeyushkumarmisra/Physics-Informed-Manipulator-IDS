/**
 * @file dual_ewma.hpp
 * What:  Fast and slow averages of each joint's disturbance. Wear changes the disturbance slowly,
 *        an attack changes it fast: the fast-minus-slow difference reacts to attacks and ignores
 *        slow drift, and the slow average on its own catches slow attacks (ramps) that the
 *        difference misses.
 * Core:  lambdaFromTau, DualEwma
 * Shell: none
 */

#pragma once

#include <array>
#include <cstddef>

#include "ids_core/params.hpp"
#include "ids_core/types.hpp"

namespace ids_core {

/**
 * Purpose:    Smoothing factor from a time constant: tau = 0.0448 s at 100 Hz gives lambda = 0.2.
 * Input:      dt double s, sample period; tau double s.
 * Output:     double in (0, 1].
 * Complexity: O(1).
 * Hazards:    tau <= 0 gives a meaningless factor.
 */
double lambdaFromTau(double dt, double tau);

/**
 * The two averages per joint and their unit-variance statistics. slow_ is the baseline (may be
 * frozen and rolled back); slow_live_ always follows the data (B23). Keeps the last kHistory
 * baselines in a fixed ring, so it never allocates.
 */
class DualEwma {
  public:
    static constexpr std::size_t kHistory = params::dual_ewma::history;

    /**
     * Purpose:    Sets both smoothing factors from time constants and resets.
     * Input:      dt double s; tau_fast, tau_slow double s.
     * Output:     None.
     * Complexity: O(dof).
     * Hazards:    None.
     */
    void configure(double dt, double tau_fast, double tau_slow);

    /**
     * Purpose:    Zeroes both averages, the statistics and the baseline history.
     * Input:      None.
     * Output:     None.
     * Complexity: O(dof).
     * Hazards:    None.
     */
    void reset();

    /**
     * Purpose:    Adds one standardised window: updates both averages, stores the baseline for
     *             rollback and recomputes both statistics. While an alarm is active the baseline
     *             stays still, so the attack is not absorbed into it.
     * Input:      x Vec7, standardised disturbance; freeze_slow bool.
     * Output:     None.
     * Complexity: O(dof), no allocation.
     * Hazards:    None.
     */
    void update(const Vec7& x, bool freeze_slow);

    /**
     * Purpose:    At an alarm onset, returns the baseline to where it was steps windows ago, so the
     *             first windows of an attack do not count as normal (B23).
     * Input:      steps int windows.
     * Output:     None.
     * Complexity: O(dof).
     * Hazards:    Goes back at most as far as the stored history; steps <= 0 does nothing.
     */
    void rollbackBaseline(int steps);

    /** The fast average per joint. */
    const Vec7& fast() const { return fast_; }
    /** The slow average used as the baseline. */
    const Vec7& slow() const { return slow_; }
    /** The slow average that always follows the data. */
    const Vec7& slowLive() const { return slow_live_; }
    /** Fast minus baseline per joint. */
    const Vec7& difference() const { return difference_; }
    /** The difference statistic, |fast - slow| / sigma_D(k). */
    const Vec7& statistic() const { return statistic_; }
    /** The slow statistic, |slow_live| / sigma_S(k). */
    const Vec7& slowStatistic() const { return slow_statistic_; }
    /** The fast smoothing factor. */
    double lambdaFast() const { return lf_; }
    /** The slow smoothing factor. */
    double lambdaSlow() const { return ls_; }

    /**
     * Purpose:    Exact standard deviation of fast - slow for white noise after k samples (a + b -
     *             2c, each term scaled by how far the averages have filled up), so the statistic
     *             has unit variance from the first window; the dissertation used the long-run value
     *             only.
     * Input:      None.
     * Output:     double.
     * Complexity: O(1).
     * Hazards:    Floored at a tiny epsilon to avoid division by zero.
     */
    double sigmaDifference() const;

    /**
     * Purpose:    Exact standard deviation of the slow average for white noise after k samples.
     * Input:      None.
     * Output:     double.
     * Complexity: O(1).
     * Hazards:    Floored at a tiny epsilon to avoid division by zero.
     */
    double sigmaSlow() const;

    /**
     * Purpose:    The long-run standard deviation of fast - slow (the dissertation's value).
     * Input:      None.
     * Output:     double.
     * Complexity: O(1).
     * Hazards:    None.
     */
    double asymptoticSigmaDifference() const;

  private:
    double lf_ = params::dual_ewma::initial_lambda_fast;
    double ls_ = params::dual_ewma::initial_lambda_slow;
    Vec7 fast_ = Vec7::Zero();
    Vec7 slow_ = Vec7::Zero();
    Vec7 slow_live_ = Vec7::Zero();
    Vec7 difference_ = Vec7::Zero();
    Vec7 statistic_ = Vec7::Zero();
    Vec7 slow_statistic_ = Vec7::Zero();
    std::array<Vec7, kHistory> history_{};
    std::size_t history_head_ = 0;
    std::size_t history_size_ = 0;
    double pf2_ = 1.0;
    double ps2_ = 1.0;
    double pfs_ = 1.0;
};

}  // namespace ids_core
