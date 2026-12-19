/**
 * @file ids_pipeline.hpp
 * What:  The complete IDS for one robot. Feed it reference samples (addReference) and one
 *        measurement per 10 ms window (process); it returns one decision per window. Modes:
 *        waiting, calibrating, (save file), armed; a calibration with the wrong fingerprint gives
 *        fault. After construction, process() never allocates memory (checked by test_realtime).
 * Core:  Mode, Measurement, IdsOutput, IdsPipeline
 * Shell: none
 */

#pragma once

#include <cstdint>
#include <optional>
#include <string>

#include "ids_core/calibration.hpp"
#include "ids_core/closed_loop_model.hpp"
#include "ids_core/config.hpp"
#include "ids_core/detector.hpp"
#include "ids_core/dual_ewma.hpp"
#include "ids_core/ekf.hpp"
#include "ids_core/params.hpp"
#include "ids_core/reference_track.hpp"
#include "iiwa_control_law/robot_model.hpp"

namespace ids_core {

/** The IDS mode, numbered as in IdsStatus.msg. */
// TYPED
enum class Mode { kWaiting = 0, kCalibrating = 1, kArmed = 2, kFault = 3 };

/** One window from the controller (see JointMeasurement.msg). */
// TYPED
struct Measurement {
    double stamp = 0.0;
    Vec7 q = Vec7::Zero();
    Vec7 v = Vec7::Zero();
    Vec7 tau = Vec7::Zero();
    std::uint64_t reference_seq = 0;
    bool halted = false;
};

/** One decision (see IdsStatus.msg). */
// TYPED
struct IdsOutput {
    Mode mode = Mode::kWaiting;
    bool valid = false;
    bool alarm = false;
    bool latched = false;
    int primary_joint = -1;
    Mask7 physics_alarm = Mask7::Constant(false);
    Mask7 command_alarm = Mask7::Constant(false);
    Vec7 disturbance = Vec7::Zero();
    Vec7 command_error = Vec7::Zero();
    Vec7 physics_statistic = Vec7::Zero();
    Vec7 physics_slow_statistic = Vec7::Zero();
    Vec7 command_statistic = Vec7::Zero();
    Vec7 friction = Vec7::Zero();
    double limit = 0.0;
    double nis = 0.0;
};

/** Model, filter, averages, detector and calibration for one robot, one window at a time. */
class IdsPipeline {
  public:
    /**
     * Purpose:    Builds the robot model from the URDF and the pipeline from the settings. The slow
     *             detector and the command check are v2 additions; thesis mode keeps the
     *             dissertation's single fast channel. The detector warm-up is 2 * tau_slow (about 4
     *             s) so the averages settle before alarms count (B23).
     * Input:      config IdsConfig; urdf string.
     * Output:     None.
     * Complexity: O(URDF size).
     * Hazards:    Throws when the URDF does not parse.
     */
    IdsPipeline(const IdsConfig& config, const std::string& urdf);

    /** The fingerprint of this model and these settings. */
    const std::string& fingerprint() const { return fingerprint_; }
    /** The settings. */
    const IdsConfig& config() const { return config_; }
    /** The current mode. */
    Mode mode() const { return mode_; }
    /** Windows to wait after arming or reset before alarms are allowed. */
    int detectorWarmupWindows() const { return detector_warmup_; }

    /**
     * Purpose:    Starts recording a calibration.
     * Input:      None.
     * Output:     None.
     * Complexity: O(samples) to clear the recorder.
     * Hazards:    None.
     */
    void startCalibration();

    /**
     * Purpose:    Turns the recorded windows into a calibration and goes back to waiting.
     * Input:      None.
     * Output:     Calibration.
     * Complexity: O(samples) plus the limit simulation.
     * Hazards:    Throws std::runtime_error unless calibrating with at least the minimum number of
     *             samples.
     */
    Calibration finishCalibration();

    /**
     * Purpose:    Starts detecting with a stored calibration. Never detects with a calibration made
     *             for another model or other settings.
     * Input:      calibration Calibration.
     * Output:     None.
     * Complexity: O(dof).
     * Hazards:    Throws std::runtime_error and enters fault on a wrong fingerprint.
     */
    void arm(const Calibration& calibration);

    /**
     * Purpose:    Clears the alarm and the latch; detection restarts after the warm-up.
     * Input:      None.
     * Output:     None.
     * Complexity: O(dof).
     * Hazards:    None.
     */
    void resetAlarm();

    /**
     * Purpose:    Adds one trusted reference sample.
     * Input:      sample ReferenceSample.
     * Output:     None.
     * Complexity: O(1).
     * Hazards:    None.
     */
    void addReference(const iiwa_control_law::ReferenceSample& sample);

    /**
     * Purpose:    One window from measurement to decision: apply the trusted payload context; skip
     *             and re-sync if the controller was halted, a payload change is too recent (B9) or
     *             the gap is implausible (B6); EKF predict and update; standardise the disturbance
     *             with the calibration; command check (the torque the reference the controller used
     *             implies, against the applied torque); calibrating: record only; armed: update the
     *             averages (baseline frozen during an alarm, v2 only) and the detector, fed zeros
     *             during the warm-up. At an alarm onset, undo the last 0.5 s of learning (v2) and
     *             name the joint whose statistic is furthest above its limit (B23). Thesis mode
     *             follows the dissertation: no friction, no freeze or rollback, only the fast
     *             channel.
     * Input:      m Measurement.
     * Output:     IdsOutput reference, valid until the next call.
     * Complexity: O(states^3 + steps * dynamics), no allocation.
     * Hazards:    Returns an invalid output while waiting, in fault, before the first reference and
     *             on the first window, which only initialises the filter.
     */
    const IdsOutput& process(const Measurement& m);

    /** The filter. */
    const Ekf& ekf() const { return ekf_; }
    /** The calibration in use. */
    const Calibration& calibration() const { return calibration_; }

  private:
    /**
     * Purpose:    Applies the trusted payload context at time t: gripper empty (mass 0) or holding
     *             the part (mass from the reference), and records when it changed.
     * Input:      t double s.
     * Output:     None.
     * Complexity: O(1).
     * Hazards:    None.
     */
    void applyContext(double t);

    IdsConfig config_;
    std::string fingerprint_;
    iiwa_control_law::RobotModel robot_;
    ClosedLoopModel model_;
    Ekf ekf_;
    ReferenceTrack track_;
    DualEwma physics_ewma_;
    DualEwma command_ewma_;
    Detector detector_;
    CalibrationRecorder recorder_;
    Calibration calibration_;
    IdsOutput out_;
    Mode mode_ = Mode::kWaiting;
    bool initialized_ = false;
    double last_stamp_ = 0.0;
    double calibration_start_ = -1.0;
    Vec7 last_tau_ = Vec7::Zero();
    int context_ = -1;
    double context_mass_ = 0.0;
    double context_change_ = -params::ids_pipeline::long_ago_s;
    bool use_slow_ = false;
    bool use_command_ = false;
    int primary_joint_ = -1;
    int detector_windows_ = 0;
    int detector_warmup_ = 0;
};

}  // namespace ids_core
