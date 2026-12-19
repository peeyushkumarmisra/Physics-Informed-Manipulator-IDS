/**
 * @file detector.hpp
 * What:  From statistics to alarms. Three channels per joint (fast difference, slow, command
 *        check), each with a debounce (N windows over the limit) and hysteresis (N windows under
 *        the hysteresis fraction of the limit to clear). The alarm is the OR of all channels; it
 *        can latch until reset.
 * Core:  DetectorOutput, ChannelBank, Detector
 * Shell: none
 */

#pragma once

#include <Eigen/Core>

#include "ids_core/config.hpp"
#include "ids_core/params.hpp"
#include "ids_core/types.hpp"

namespace ids_core {

/** Which channels and joints are alarming, and whether this window is a new onset. */
// TYPED
struct DetectorOutput {
    bool alarm = false;
    bool latched = false;
    bool onset = false;
    Mask7 physics = Mask7::Constant(false);
    Mask7 physics_slow = Mask7::Constant(false);
    Mask7 command = Mask7::Constant(false);
};

/** One channel for 7 joints: debounce and hysteresis per joint. */
class ChannelBank {
  public:
    /**
     * Purpose:    Clears the counters and the active flags.
     * Input:      None.
     * Output:     None.
     * Complexity: O(dof).
     * Hazards:    None.
     */
    void reset();

    /**
     * Purpose:    Adds one window. A quiet joint alarms after debounce windows in a row above the
     *             limit; an alarming joint clears after clear_count windows in a row below
     *             hysteresis * limit.
     * Input:      statistic Vec7; limit double; debounce int; clear_count int; hysteresis double.
     * Output:     None.
     * Complexity: O(dof).
     * Hazards:    limit_selection.cpp simulates the same rules, so the false-alarm budget holds for
     *             exactly this logic.
     */
    void step(const Vec7& statistic, double limit, int debounce, int clear_count,
              double hysteresis);

    /**
     * Purpose:    The joints alarming in this channel.
     * Input:      None.
     * Output:     Mask7.
     * Complexity: O(1).
     * Hazards:    None.
     */
    const Mask7& active() const { return active_; }

  private:
    Eigen::Array<int, kDof, 1> over_ = Eigen::Array<int, kDof, 1>::Zero();
    Eigen::Array<int, kDof, 1> under_ = Eigen::Array<int, kDof, 1>::Zero();
    Mask7 active_ = Mask7::Constant(false);
};

/** The three channels, the alarm OR, the latch and the onset flag. */
class Detector {
  public:
    /**
     * Purpose:    Sets the rules and the two limits, then resets.
     * Input:      config DetectorConfig; limit, slow_limit double.
     * Output:     None.
     * Complexity: O(dof).
     * Hazards:    None.
     */
    void configure(const DetectorConfig& config, double limit, double slow_limit);

    /**
     * Purpose:    Clears every channel, the alarm and the latch.
     * Input:      None.
     * Output:     None.
     * Complexity: O(dof).
     * Hazards:    None.
     */
    void reset();

    /**
     * Purpose:    Adds one window of statistics and decides the alarm; onset marks the first window
     *             of a new alarm (used for rollback and attribution).
     * Input:      physics, physics_slow, command Vec7 statistics; use_slow, use_command bool.
     * Output:     DetectorOutput reference, valid until the next call.
     * Complexity: O(dof).
     * Hazards:    None.
     */
    const DetectorOutput& update(const Vec7& physics, const Vec7& physics_slow, const Vec7& command,
                                 bool use_slow, bool use_command);

    /**
     * Purpose:    The last decision.
     * Input:      None.
     * Output:     DetectorOutput reference.
     * Complexity: O(1).
     * Hazards:    None.
     */
    const DetectorOutput& output() const { return out_; }

    /**
     * Purpose:    The fast-channel limit.
     * Input:      None.
     * Output:     double.
     * Complexity: O(1).
     * Hazards:    None.
     */
    double limit() const { return limit_; }

    /**
     * Purpose:    The slow-channel limit.
     * Input:      None.
     * Output:     double.
     * Complexity: O(1).
     * Hazards:    None.
     */
    double slowLimit() const { return slow_limit_; }

  private:
    DetectorConfig config_;
    double limit_ = params::detector::default_limit;
    double slow_limit_ = params::detector::default_limit;
    ChannelBank physics_;
    ChannelBank slow_;
    ChannelBank command_;
    DetectorOutput out_;
};

}  // namespace ids_core
