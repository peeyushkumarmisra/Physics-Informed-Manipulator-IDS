/**
 * @file ekf.hpp
 * What:  Extended Kalman filter over one 10 ms window. Tracks the arm's state (and friction in
 *        extended mode) and estimates, for every window, the extra torque per joint that would
 *        explain what the encoders saw. That torque estimate (the disturbance) is what the detector
 *        watches.
 * Core:  EkfOutput, Ekf
 * Shell: none
 */

#pragma once

#include <array>
#include <cstddef>

#include "ids_core/closed_loop_model.hpp"
#include "ids_core/config.hpp"
#include "ids_core/params.hpp"
#include "ids_core/types.hpp"

namespace ids_core {

/**
 * Everything one filter step produced: innovation, anchored residual, NIS, and the estimated extra
 * torque per joint over the window (N*m) with its expected noise, used to put every joint on the
 * same scale.
 */
// TYPED
struct EkfOutput {
    Vec14 innovation = Vec14::Zero();
    Vec14 anchored_residual = Vec14::Zero();
    Mat14 innovation_covariance = Mat14::Identity();
    double nis = 0.0;
    Vec7 disturbance = Vec7::Zero();
    Vec7 disturbance_std = Vec7::Ones();
    bool friction_updated = false;
};

/**
 * The window filter. Keeps the last kHistory friction estimates in a fixed ring for rollback, so it
 * never allocates.
 */
class Ekf {
  public:
    static constexpr std::size_t kHistory = params::ekf::history;

    /**
     * Purpose:    Sets the noise matrices and starts from rest. Thesis mode has no friction states:
     *             their noise and uncertainty stay zero.
     * Input:      model ClosedLoopModel, kept by reference; config EkfConfig; mode EstimatorMode.
     * Output:     None.
     * Complexity: O(states^2).
     * Hazards:    The model must outlive the filter.
     */
    Ekf(ClosedLoopModel& model, const EkfConfig& config, EstimatorMode mode);

    /**
     * Purpose:    Starts the filter at a known state with the initial uncertainty.
     * Input:      q, v Vec7; b Vec7 friction (ignored in thesis mode).
     * Output:     None.
     * Complexity: O(states^2).
     * Hazards:    Clears the friction history.
     */
    void initialize(const Vec7& q, const Vec7& v, const Vec7& b);

    /**
     * Purpose:    Jumps to the measured state without detecting (halted windows, payload handover).
     *             Friction and its uncertainty are kept; only position and velocity are reset.
     * Input:      q, v Vec7 measured.
     * Output:     None.
     * Complexity: O(states^2).
     * Hazards:    None.
     */
    void resync(const Vec7& q, const Vec7& v);

    /**
     * Purpose:    Runs the closed-loop model over the window and propagates the covariance. The
     *             anchor prediction starts from the measured state at the window start, so its
     *             residual isolates what happened inside this window only (B1). During an alarm,
     *             friction is frozen so it does not drift to absorb the attack.
     * Input:      t0 double s; steps int ticks; track ReferenceTrack, kept until update;
     *             applied_torque Vec7 N*m; freeze_friction bool.
     * Output:     None.
     * Complexity: O(steps * dynamics + states^3).
     * Hazards:    track must stay valid until update is called.
     */
    void predict(double t0, int steps, const ReferenceTrack& track, const Vec7& applied_torque,
                 bool freeze_friction);

    /**
     * Purpose:    Corrects the state with the encoders and estimates the disturbance d_hat = Phi^-1
     *             * velocity residual, a physical torque per joint, so an attack on joint i shows
     *             up on joint i. Friction is learned only in extended mode, outside alarms and when
     *             the window is explained well (NIS under the gate), and is kept between 0 and its
     *             maximum. The Joseph-form update keeps the covariance symmetric and positive. The
     *             residual noise is propagated through the window (B10): with a heavy payload the
     *             same encoder noise means more torque. One Gauss-Newton pass replays the window
     *             with the estimate and removes cross-talk between joints (B3).
     * Input:      q_measured, v_measured Vec7; allow_friction_update bool.
     * Output:     EkfOutput reference, valid until the next call.
     * Complexity: O(states^3 + refine_iterations * steps * dynamics).
     * Hazards:    NIS averages 14 only if the noise model were exact; the v1.2 runs show a median
     *             of about 4.6 (a conservative model).
     */
    const EkfOutput& update(const Vec7& q_measured, const Vec7& v_measured,
                            bool allow_friction_update);

    /**
     * Purpose:    Restores the friction estimate from steps windows ago (alarm onset), never the
     *             one just stored.
     * Input:      steps int windows.
     * Output:     None.
     * Complexity: O(dof).
     * Hazards:    Does nothing in thesis mode, with no history, or for steps <= 0.
     */
    void rollbackFriction(int steps);

    /** The current state estimate. */
    const State& state() const { return x_; }
    /** The current state covariance. */
    const Mat21& covariance() const { return p_; }
    /** The last window's state transition Jacobian F. */
    const Mat21& transition() const { return f_; }
    /** The last window's disturbance map G (Phi). */
    const Mat21x7& disturbanceMap() const { return g_; }
    /** The last update's output. */
    const EkfOutput& output() const { return out_; }
    /** The estimator mode. */
    EstimatorMode mode() const { return mode_; }

  private:
    ClosedLoopModel& model_;
    EkfConfig config_;
    EstimatorMode mode_;
    State x_;
    Mat21 p_;
    Mat21 f_;
    Mat21x7 g_;
    Vec21 q_diag_;
    Vec14 r_diag_;
    EkfOutput out_;
    State anchor_;
    State window_start_;
    const ReferenceTrack* track_ = nullptr;
    double window_t0_ = 0.0;
    int window_steps_ = 0;
    Vec7 window_torque_ = Vec7::Zero();
    Vec7 last_q_;
    Vec7 last_v_;
    std::array<Vec7, kHistory> friction_history_{};
    std::size_t history_head_ = 0;
    std::size_t history_size_ = 0;
};

}  // namespace ids_core
