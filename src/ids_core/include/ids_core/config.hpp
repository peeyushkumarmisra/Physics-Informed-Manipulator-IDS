/**
 * @file config.hpp
 * What:  Every setting of the IDS in one place. Defaults come from params.yaml (the values used for
 *        the v1.2 results). Each field is also a ROS parameter with the same dotted name (see
 *        ids_ros/parameters.cpp), and every field that changes detection is part of the calibration
 *        fingerprint, so a calibration can never be reused with different settings.
 * Core:  InputSource, EstimatorMode, ModelConfig, EkfConfig, EwmaConfig, DetectorConfig, IdsConfig
 * Shell: none
 */

#pragma once

#include <string>

#include "ids_core/params.hpp"
#include "iiwa_control_law/control_law.hpp"
#include "iiwa_control_law/robot_model.hpp"

namespace ids_core {

/**
 * What drives the model: the trusted PLC reference (v2) or the commanded torque (the dissertation's
 * design, which an attacker on the setpoint path also controls).
 */
// TYPED
enum class InputSource { kTrustedReference, kCommandedTorque };

/** Thesis: no friction states (dissertation). Extended: friction learned per joint (v2). */
// TYPED
enum class EstimatorMode { kThesis, kExtended };

/**
 * How the IDS replays the controller; must match the controller's settings exactly.
 * controller_period is the 1 kHz tick (10 ticks per 10 ms window); reference_hold is how long a
 * reference sample is extrapolated before holding, as in the controller.
 */
// TYPED
struct ModelConfig {
    double controller_period = params::config::controller_period_s;
    double reference_hold = params::config::reference_hold_s;
    double reference_latency = 0.0;
    std::string tip_joint = "joint_a7";
    iiwa_control_law::Gains gains = iiwa_control_law::Gains::iiwaDefault();
    iiwa_control_law::Payload nominal_payload = defaultPayload();

    /**
     * Purpose:    The nominal payload of the robot model.
     * Input:      None.
     * Output:     iiwa_control_law::Payload.
     * Complexity: O(1).
     * Hazards:    None.
     */
    static iiwa_control_law::Payload defaultPayload() { return iiwa_control_law::defaultPayload(); }
};

/**
 * Kalman filter noise settings: q_* is how much the model may be wrong per tick, r_* the encoder
 * noise, p0_* the initial uncertainty. q_friction is small because friction should change slowly
 * (wear), not jump (open item B24). Friction is only learned in windows under nis_gate (chi-square,
 * 14 dof, about 0.1 % tail), so an attack is not learned as friction. At an alarm onset the last
 * rollback_steps windows of learning are undone. refine_iterations Gauss-Newton refinements remove
 * cross-talk in the disturbance estimate (B3).
 */
// TYPED
struct EkfConfig {
    double q_position = params::config::q_position;
    double q_velocity = params::config::q_velocity;
    double q_friction = params::config::q_friction;
    double r_position = params::config::r_position;
    double r_velocity = params::config::r_velocity;
    double p0_position = params::config::p0_position;
    double p0_velocity = params::config::p0_velocity;
    double p0_friction = 1.0;
    double friction_max = params::config::friction_max;
    double nis_gate = params::config::nis_gate;
    int rollback_steps = params::config::rollback_steps;
    int refine_iterations = 1;
};

/**
 * Time constants of the two averages: lambda = 0.2 (fast) and 0.005 (slow) at 100 Hz, the
 * dissertation's values.
 */
// TYPED
struct EwmaConfig {
    double tau_fast = params::config::tau_fast_s;
    double tau_slow = params::config::tau_slow_s;
};

/**
 * How readings become alarms. The false-alarm budget (at most one per 8 hours) is shared by all
 * channels and joints. An alarm needs debounce windows in a row above the limit, so one noisy
 * window is not enough, and clears after clear_count windows below hysteresis times the limit.
 */
// TYPED
struct DetectorConfig {
    double false_alarm_budget_per_hour = params::config::false_alarm_budget_per_hour;
    int debounce = params::config::debounce;
    int clear_count = params::config::clear_count;
    double hysteresis = params::config::hysteresis;
    bool latch = true;
    bool use_slow_detector = true;
    bool use_command_check = true;
    double limit_override = 0.0;
    double slow_limit_override = 0.0;
    double sigma_floor = params::config::sigma_floor;
};

/**
 * Top-level configuration. For context_guard seconds after the trusted payload context changes
 * (grab or release) the IDS re-syncs instead of detecting, because the physical handover is not
 * modelled (B9).
 */
// TYPED
struct IdsConfig {
    InputSource input_source = InputSource::kTrustedReference;
    EstimatorMode mode = EstimatorMode::kExtended;
    double nominal_rate_hz = params::config::nominal_rate_hz;
    int max_steps_per_window = params::config::max_steps_per_window;
    double context_guard = params::config::context_guard;
    ModelConfig model;
    EkfConfig ekf;
    EwmaConfig ewma;
    DetectorConfig detector;
};

}  // namespace ids_core
