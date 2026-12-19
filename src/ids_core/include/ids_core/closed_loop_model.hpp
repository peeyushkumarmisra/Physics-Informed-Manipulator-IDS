/**
 * @file closed_loop_model.hpp
 * What:  Predicts the arm under its own controller. This is the heart of the IDS: given the trusted
 *        PLC reference it replays the controller and the arm's physics tick by tick, so the IDS
 *        knows how the arm should move. An attacker who changes the setpoint makes the arm move
 *        differently, and that difference is what gets detected.
 * Core:  ClosedLoopModel
 * Shell: none
 */

#pragma once

#include "ids_core/config.hpp"
#include "ids_core/reference_track.hpp"
#include "ids_core/types.hpp"
#include "iiwa_control_law/robot_model.hpp"

namespace ids_core {

/** Controller plus rigid-body physics, one 1 ms tick at a time. */
class ClosedLoopModel {
  public:
    /**
     * Purpose:    Binds the model to a robot and the controller settings.
     * Input:      model RobotModel, kept by reference; config ModelConfig; source InputSource.
     * Output:     None.
     * Complexity: O(1).
     * Hazards:    The robot model must outlive this object.
     */
    ClosedLoopModel(iiwa_control_law::RobotModel& model, const ModelConfig& config,
                    InputSource source);

    /**
     * Purpose:    Advances the state by a number of controller ticks. Each tick computes the
     *             controller torque (from the trusted reference in v2, so a falsified setpoint
     *             cannot hide inside it; or the reported torque in thesis mode, which is why thesis
     *             mode is blind to setpoint attacks, finding M1), subtracts viscous friction b*v,
     *             adds an optional disturbance and integrates with semi-implicit Euler. Optionally
     *             returns the Jacobians F (state to state) and G (constant disturbance over the
     *             window to the end state, the map Phi).
     * Input:      x State, updated in place; t0 double s; steps int ticks; track ReferenceTrack;
     *             applied_torque Vec7 N*m; f Mat21 pointer or nullptr; g Mat21x7 pointer or
     *             nullptr; disturbance Vec7 pointer or nullptr.
     * Output:     None.
     * Complexity: O(steps * dynamics); the analytic Jacobians keep a 10 ms window real-time.
     * Hazards:    A clamped torque no longer depends on the state, so the controller terms drop out
     *             of F.
     */
    void propagate(State& x, double t0, int steps, const ReferenceTrack& track,
                   const Vec7& applied_torque, Mat21* f, Mat21x7* g,
                   const Vec7* disturbance = nullptr);

    /**
     * Purpose:    Torque the controller should apply for a reference sample (command check).
     * Input:      q, v Vec7; sample ReferenceSample; t double s.
     * Output:     Vec7 N*m.
     * Complexity: O(dynamics).
     * Hazards:    None.
     */
    Vec7 nominalTorque(const Vec7& q, const Vec7& v,
                       const iiwa_control_law::ReferenceSample& sample, double t);

    /**
     * Purpose:    The input source.
     * Input:      None.
     * Output:     InputSource.
     * Complexity: O(1).
     * Hazards:    None.
     */
    InputSource source() const { return source_; }

    /**
     * Purpose:    The robot model.
     * Input:      None.
     * Output:     RobotModel reference.
     * Complexity: O(1).
     * Hazards:    None.
     */
    iiwa_control_law::RobotModel& robot() { return model_; }

  private:
    iiwa_control_law::RobotModel& model_;
    ModelConfig config_;
    InputSource source_;
    Mat7 da_dq_;
    Mat7 da_dv_;
    Mat7 minv_;
    Mat7 dg_dq_;
    Mat21 step_;
    Mat21x7 step_input_;
};

}  // namespace ids_core
