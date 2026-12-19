/**
 * @file tracking_core.hpp
 * What:  Controller logic without ROS. States: waiting (hold), resuming (blend in), tracking;
 *        halted on an IDS alarm (only if enabled) or starved when references stop, both holding the
 *        measured position and resuming with a blend. Also the decimator that turns 10 controller
 *        ticks into one IDS window, and the tick clock that gives exact 1 ms steps in simulation
 *        (B19).
 * Core:  TrackingConfig, TrackingState, TrackingOutput, MeasurementDecimator, TickClock,
 *        TrackingCore
 * Shell: none
 */

#pragma once

#include <cstdint>

#include "iiwa_control_law/control_law.hpp"
#include "iiwa_control_law/robot_model.hpp"
#include "iiwa_controllers/params.hpp"

namespace iiwa_controllers {

using iiwa_control_law::Vec7;

/**
 * Gains and payload must match the IDS's settings (same defaults). With no new reference for
 * reference_timeout the controller stops and holds (starved); it blends back onto the reference
 * over resume_time; a period over overrun_factor times the nominal one counts as a missed deadline.
 * halt_on_alarm is the safety reaction to the IDS, off in the v1.2 runs.
 */
// TYPED
struct TrackingConfig {
    iiwa_control_law::Gains gains = iiwa_control_law::Gains::iiwaDefault();
    iiwa_control_law::Payload nominal_payload = iiwa_control_law::defaultPayload();
    double reference_hold = params::tracking_core::reference_hold_s;
    double reference_timeout = params::tracking_core::reference_timeout_s;
    double resume_time = params::tracking_core::resume_time_s;
    double nominal_period = params::tracking_core::nominal_period_s;
    double overrun_factor = params::tracking_core::overrun_factor;
    bool halt_on_alarm = false;
};

/** Controller modes; anything other than tracking is reported as halted to the IDS. */
// TYPED
enum class TrackingState { kWaiting, kTracking, kHalted, kStarved, kResuming };

/** One tick's torque, state, halted flag and the reference sequence number used. */
// TYPED
struct TrackingOutput {
    Vec7 torque = Vec7::Zero();
    TrackingState state = TrackingState::kWaiting;
    bool halted = true;
    std::uint64_t reference_seq = 0;
};

/**
 * Publishes every Nth tick. A window is marked halted if any tick in it was not tracking, so the
 * IDS never predicts tracking for a window that held or blended (B6).
 */
class MeasurementDecimator {
  public:
    /**
     * Purpose:    Sets the decimation.
     * Input:      every int ticks; values below 1 become 1.
     * Output:     None.
     * Complexity: O(1).
     * Hazards:    None.
     */
    explicit MeasurementDecimator(int every) : every_(every > 0 ? every : 1) {}

    /**
     * Purpose:    Starts a new window sequence.
     * Input:      None.
     * Output:     None.
     * Complexity: O(1).
     * Hazards:    None.
     */
    void reset() {
        count_ = 0;
        pending_ = false;
        first_ = true;
    }

    /**
     * Purpose:    Adds one tick and tells whether to publish now, with the window's halted flag.
     * Input:      halted bool, this tick; window_halted bool, written when publishing.
     * Output:     bool, true on a publishing tick.
     * Complexity: O(1).
     * Hazards:    None.
     */
    bool tick(bool halted, bool& window_halted) {
        const bool publish = count_ % every_ == 0;
        ++count_;
        if (!publish) {
            pending_ = pending_ || halted;
            return false;
        }
        window_halted = first_ ? halted : (pending_ || halted);
        first_ = false;
        pending_ = halted;
        return true;
    }

    /**
     * Purpose:    Carries a window's halted flag into the next window when its measurement could
     *             not be published.
     * Input:      window_halted bool.
     * Output:     None.
     * Complexity: O(1).
     * Hazards:    None.
     */
    void defer(bool window_halted) { pending_ = pending_ || window_halted; }

  private:
    int every_;
    long count_ = 0;
    bool pending_ = false;
    bool first_ = true;
};

/**
 * Simulation clock for the controller: anchors on the first update, then advances exactly one
 * period per update, so measurement stamps become exact 10 ms windows that the IDS can replay tick
 * for tick (B19).
 */
class TickClock {
  public:
    /**
     * Purpose:    Sets the tick period.
     * Input:      period_ns int64; values below 1 become 1.
     * Output:     None.
     * Complexity: O(1).
     * Hazards:    None.
     */
    explicit TickClock(std::int64_t period_ns = params::tracking_core::tick_period_ns)
        : period_ns_(period_ns > 0 ? period_ns : 1) {}

    /**
     * Purpose:    Re-anchors on the next update.
     * Input:      None.
     * Output:     None.
     * Complexity: O(1).
     * Hazards:    None.
     */
    void reset() { started_ = false; }

    /**
     * Purpose:    The time of this update.
     * Input:      external_ns int64, the clock time, used only to anchor.
     * Output:     int64 ns.
     * Complexity: O(1).
     * Hazards:    Ignores later external times, so a slow /clock does not shift the timeline.
     */
    std::int64_t next(std::int64_t external_ns) {
        if (!started_) {
            epoch_ns_ = external_ns;
            ticks_ = 0;
            started_ = true;
        }
        return epoch_ns_ + period_ns_ * ticks_++;
    }

    /** The tick period in ns. */
    std::int64_t period_ns() const { return period_ns_; }

  private:
    std::int64_t period_ns_;
    std::int64_t epoch_ns_ = 0;
    std::int64_t ticks_ = 0;
    bool started_ = false;
};

/** The controller's decision logic and torque computation. */
class TrackingCore {
  public:
    /**
     * Purpose:    Binds the core to a robot model and settings.
     * Input:      model RobotModel, kept by reference; config TrackingConfig.
     * Output:     None.
     * Complexity: O(1).
     * Hazards:    The model must outlive the core.
     */
    TrackingCore(iiwa_control_law::RobotModel& model, const TrackingConfig& config);

    /**
     * Purpose:    Takes a new reference sample.
     * Input:      sample ReferenceSample.
     * Output:     None.
     * Complexity: O(1).
     * Hazards:    None.
     */
    void setReference(const iiwa_control_law::ReferenceSample& sample);

    /**
     * Purpose:    One tick: count missed deadlines (the IDS assumes 1 ms ticks), apply the payload
     *             context, update the state machine (starved when the stream stopped, halted only
     *             if the halt chain is enabled, blend from the hold position over resume_time) and
     *             compute the torque with the shared control law, the same law the IDS replays.
     * Input:      t double s; period double s; q, v Vec7 measured; alarm bool.
     * Output:     TrackingOutput reference, valid until the next call.
     * Complexity: O(dof) plus the gravity computation.
     * Hazards:    None.
     */
    const TrackingOutput& update(double t, double period, const Vec7& q, const Vec7& v, bool alarm);

    /** The settings. */
    const TrackingConfig& config() const { return config_; }
    /** The last tick's output. */
    const TrackingOutput& output() const { return out_; }
    /** The position held while not tracking. */
    const Vec7& holdPosition() const { return hold_; }
    /** Tells whether a reference has arrived. */
    bool hasReference() const { return has_reference_; }
    /** Number of missed deadlines. */
    long overruns() const { return overruns_; }

  private:
    /**
     * Purpose:    Gravity feed-forward follows the payload context in the reference: gripper empty
     *             or holding the part.
     * Input:      None.
     * Output:     None.
     * Complexity: O(1).
     * Hazards:    None.
     */
    void applyContext();

    /**
     * Purpose:    Holds the given position in the given state.
     * Input:      q Vec7 rad; state TrackingState.
     * Output:     None.
     * Complexity: O(dof).
     * Hazards:    None.
     */
    void enterHold(const Vec7& q, TrackingState state);

    /**
     * Purpose:    Starts blending back onto the reference, or tracks at once when resume_time is 0.
     * Input:      t double s.
     * Output:     None.
     * Complexity: O(1).
     * Hazards:    None.
     */
    void startResume(double t);

    iiwa_control_law::RobotModel& model_;
    TrackingConfig config_;
    iiwa_control_law::ReferenceSample reference_;
    bool has_reference_ = false;
    int context_ = -1;
    double context_mass_ = -1.0;
    Vec7 hold_ = Vec7::Zero();
    bool hold_set_ = false;
    double resume_start_ = 0.0;
    long overruns_ = 0;
    TrackingOutput out_;
};

}  // namespace iiwa_controllers
