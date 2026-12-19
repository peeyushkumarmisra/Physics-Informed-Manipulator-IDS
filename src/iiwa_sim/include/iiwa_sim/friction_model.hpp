/**
 * @file friction_model.hpp
 * What:  Wear schedule and torque composition, kept free of Gazebo so both are unit-tested.
 *        FrictionSchedule is the coefficient of each joint over time (see friction.yaml);
 *        ForceComposer adds the friction torque to the torque the controller wrote, without ever
 *        adding it twice when the command is not rewritten.
 * Core:  FrictionChannel, FrictionSchedule, ForceComposer
 * Shell: none
 */

#pragma once

#include <algorithm>
#include <cstddef>
#include <utility>
#include <vector>

namespace iiwa_sim {

/** Wear of one joint: initial coefficient, growth rate and maximum. */
// TYPED
struct FrictionChannel {
    double initial = 0.0;
    double rate = 0.0;
    double max = 0.0;
};

/** The wear schedule of every joint. */
class FrictionSchedule {
  public:
    /**
     * Purpose:    An empty schedule.
     * Input:      None.
     * Output:     None.
     * Complexity: O(1).
     * Hazards:    None.
     */
    FrictionSchedule() = default;

    /**
     * Purpose:    A schedule with a start delay and one channel per joint.
     * Input:      delay double s; channels vector of FrictionChannel.
     * Output:     None.
     * Complexity: O(1).
     * Hazards:    None.
     */
    FrictionSchedule(double delay, std::vector<FrictionChannel> channels)
        : delay_(delay), channels_(std::move(channels)) {}

    /** Number of channels. */
    std::size_t size() const { return channels_.size(); }
    /** Seconds before wear starts. */
    double delay() const { return delay_; }
    /** One channel, no bounds check. */
    const FrictionChannel& channel(std::size_t i) const { return channels_[i]; }

    /**
     * Purpose:    Coefficient of a joint at time t: linear growth after the delay, capped, never
     *             below the initial value or 0.
     * Input:      i size_t joint; t double s.
     * Output:     double N*m*s/rad.
     * Complexity: O(1).
     * Hazards:    No bounds check on i.
     */
    double coefficient(std::size_t i, double t) const {
        const FrictionChannel& c = channels_[i];
        const double grown = c.initial + c.rate * std::max(0.0, t - delay_);
        return std::max(0.0, std::min(grown, std::max(c.max, c.initial)));
    }

  private:
    double delay_ = 0.0;
    std::vector<FrictionChannel> channels_;
};

/** Adds friction to the joint's force command exactly once per step. */
class ForceComposer {
  public:
    /**
     * Purpose:    If the controller rewrote the command this step, adds friction to it; if the
     *             command is still our own previous value, replaces our old friction term instead
     *             of stacking it.
     * Input:      current_command double N*m; friction_torque double N*m.
     * Output:     double, the command to write.
     * Complexity: O(1).
     * Hazards:    Relies on exact equality with the last written value.
     */
    double compose(double current_command, double friction_torque) {
        const double base = written_ && current_command == last_written_
                                ? current_command - last_friction_
                                : current_command;
        last_friction_ = friction_torque;
        last_written_ = base + friction_torque;
        written_ = true;
        return last_written_;
    }

  private:
    bool written_ = false;
    double last_written_ = 0.0;
    double last_friction_ = 0.0;
};

}  // namespace iiwa_sim
