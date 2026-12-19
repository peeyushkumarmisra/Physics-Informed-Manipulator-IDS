/**
 * @file calibration.hpp
 * What:  Calibrate once, reuse safely. A calibration stores the normal mean and spread of every
 *        joint's disturbance, the scale of each statistic, the learned friction and the two limits.
 *        The fingerprint ties it to the robot model and the IDS settings: an IDS with a different
 *        model or settings refuses it instead of producing wrong alarms.
 * Core:  Calibration, modelSignature, configSignature, computeFingerprint, CalibrationRecorder
 * Shell: saveCalibration, loadCalibration
 */

#pragma once

#include <string>
#include <vector>

#include "ids_core/config.hpp"
#include "ids_core/params.hpp"
#include "ids_core/types.hpp"

namespace ids_core {

/** Contents of ids_v2.yaml and ids_thesis.yaml (see saveCalibration). */
// TYPED
struct Calibration {
    std::string fingerprint;
    double duration_s = 0.0;
    long samples = 0;
    Vec7 physics_mean = Vec7::Zero();
    Vec7 physics_std = Vec7::Ones();
    Vec7 command_mean = Vec7::Zero();
    Vec7 command_std = Vec7::Ones();
    Vec7 physics_scale = Vec7::Ones();
    Vec7 slow_scale = Vec7::Ones();
    Vec7 command_scale = Vec7::Ones();
    Vec7 friction_initial = Vec7::Zero();
    double limit = params::calibration::default_limit;
    double slow_limit = params::calibration::default_limit;
};

/**
 * Purpose:    Text describing the robot model as Pinocchio parsed it (joints, axes, placements,
 *             inertias, limits), so comments, formatting and simulator-only tags do not change the
 *             fingerprint, while any change to the dynamics does (B8).
 * Input:      urdf string; tip_joint name.
 * Output:     std::string.
 * Complexity: O(joints).
 * Hazards:    Throws when the URDF does not parse or the tip joint is missing.
 */
std::string modelSignature(const std::string& urdf, const std::string& tip_joint);

/**
 * Purpose:    Text listing every IDS setting that changes predictions, statistics or limits.
 * Input:      config IdsConfig.
 * Output:     std::string.
 * Complexity: O(1).
 * Hazards:    A new setting that affects detection must be added here, or old calibrations stay
 *             accepted.
 */
std::string configSignature(const IdsConfig& config);

/**
 * Purpose:    SHA-256 of the model signature and the configuration signature.
 * Input:      urdf string; config IdsConfig.
 * Output:     std::string, 64 hex characters.
 * Complexity: O(joints + URDF size).
 * Hazards:    Same as modelSignature.
 */
std::string computeFingerprint(const std::string& urdf, const IdsConfig& config);

/**
 * Purpose:    Writes a calibration as plain YAML, so it can be read and checked by hand.
 * Input:      calibration Calibration; path string.
 * Output:     None.
 * Complexity: O(1).
 * Hazards:    Throws std::runtime_error when the file cannot be written; overwrites it.
 */
void saveCalibration(const Calibration& calibration, const std::string& path);

/**
 * Purpose:    Reads a calibration file written by saveCalibration.
 * Input:      path string.
 * Output:     Calibration.
 * Complexity: O(file size).
 * Hazards:    Throws (yaml-cpp or std::runtime_error) on a missing file, a missing field or a list
 *             of the wrong length.
 */
Calibration loadCalibration(const std::string& path);

/** Collects standardised disturbances during the calibration run. */
class CalibrationRecorder {
  public:
    /**
     * Purpose:    Drops every recorded sample.
     * Input:      None.
     * Output:     None.
     * Complexity: O(samples).
     * Hazards:    None.
     */
    void clear();

    /**
     * Purpose:    Records one window's disturbance, and its command error when the command check is
     *             on.
     * Input:      physics Vec7 N*m; command Vec7 pointer or nullptr.
     * Output:     None.
     * Complexity: O(1) amortised.
     * Hazards:    Allocates; only used while calibrating, never while armed.
     */
    void add(const Vec7& physics, const Vec7* command);

    /**
     * Purpose:    Number of recorded windows.
     * Input:      None.
     * Output:     long.
     * Complexity: O(1).
     * Hazards:    None.
     */
    long samples() const { return static_cast<long>(physics_.size()); }

    /**
     * Purpose:    Turns the recorded windows into a calibration: per-joint mean and spread, the
     *             spread of each statistic on the calibration data (scale), and the limits from the
     *             false-alarm budget, which is shared by every channel of every joint.
     * Input:      config IdsConfig; fingerprint string; friction Vec7, the learned friction;
     *             duration_s double s.
     * Output:     Calibration.
     * Complexity: O(samples) plus the limit simulation.
     * Hazards:    Fixed seeds (7 and 11) make the same settings always give the same limits; a
     *             positive limit override replaces the simulated limit.
     */
    Calibration finalize(const IdsConfig& config, const std::string& fingerprint,
                         const Vec7& friction, double duration_s) const;

  private:
    std::vector<Vec7> physics_;
    std::vector<Vec7> command_;
};

}  // namespace ids_core
