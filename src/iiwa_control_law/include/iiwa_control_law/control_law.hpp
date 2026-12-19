/**
 * @file control_law.hpp
 * What:  The joint control law (PD + gravity feed-forward), used by both iiwa_controllers (the
 *        robot) and ids_core (the closed-loop model). The IDS detects attacks by predicting how the
 *        robot should move when it follows the trusted PLC reference, and that prediction is only
 *        right if the IDS uses exactly the controller's law, gains and limits. The reference is
 *        held between 10 ms samples (first-order hold); torque = Kp*(q_ref - q) + Kd*(v_ref - v) +
 *        gravity, clamped to the joint's effort limit.
 * Core:  Gains, ReferenceSample, ReferencePoint, referenceAt, computeTorque, holdTorque
 * Shell: none
 */

#pragma once

#include <cstdint>

#include "iiwa_control_law/params.hpp"
#include "iiwa_control_law/types.hpp"

namespace iiwa_control_law {

/** Controller gains and torque limits per joint (a1..a7). */
// TYPED
struct Gains {
    Vec7 kp;
    Vec7 kd;
    Vec7 effort_limit;

    /**
     * Purpose:    Default gains for the KUKA LBR iiwa 14 from params.yaml. The controller and the
     *             IDS must use the same values; the IDS's gains are part of its calibration
     *             fingerprint, so changing them invalidates an old calibration.
     * Input:      None.
     * Output:     Gains.
     * Complexity: O(dof).
     * Hazards:    None.
     */
    static Gains iiwaDefault() {
        Gains g;
        g.kp << testbed::robot::kp[0], testbed::robot::kp[1], testbed::robot::kp[2],
            testbed::robot::kp[3], testbed::robot::kp[4], testbed::robot::kp[5],
            testbed::robot::kp[6];
        g.kd << testbed::robot::kd[0], testbed::robot::kd[1], testbed::robot::kd[2],
            testbed::robot::kd[3], testbed::robot::kd[4], testbed::robot::kd[5],
            testbed::robot::kd[6];
        g.effort_limit << testbed::robot::effort_limits_nm[0], testbed::robot::effort_limits_nm[1],
            testbed::robot::effort_limits_nm[2], testbed::robot::effort_limits_nm[3],
            testbed::robot::effort_limits_nm[4], testbed::robot::effort_limits_nm[5],
            testbed::robot::effort_limits_nm[6];
        return g;
    }
};

/** One sample of the PLC reference, as received (see JointReference.msg). */
// TYPED
struct ReferenceSample {
    double stamp = 0.0;
    std::uint64_t seq = 0;
    Vec7 position = Vec7::Zero();
    Vec7 velocity = Vec7::Zero();
    Vec7 acceleration = Vec7::Zero();
    std::uint8_t payload_context = 0;
    double payload_mass = 0.0;
};

/** The reference evaluated at one controller tick. */
// TYPED
struct ReferencePoint {
    Vec7 position;
    Vec7 velocity;
};

/**
 * Purpose:    First-order hold: between samples, move along the sample's velocity. If the next
 *             sample is late by more than max_hold, stop extrapolating and hold still (safe
 *             behaviour).
 * Input:      sample ReferenceSample; t double s; max_hold double s.
 * Output:     ReferencePoint.
 * Complexity: O(dof).
 * Hazards:    None.
 */
inline ReferencePoint referenceAt(const ReferenceSample& sample, double t, double max_hold) {
    const double dt = t - sample.stamp;
    if (dt <= 0.0) {
        return {sample.position, sample.velocity};
    }
    if (dt > max_hold) {
        return {sample.position + sample.velocity * max_hold, Vec7::Zero()};
    }
    return {sample.position + sample.velocity * dt, sample.velocity};
}

/**
 * Purpose:    The control law, clamped to the motor limits as the real drive would. A setpoint
 *             attack of gamma rad on joint i changes the torque by Kp_i * gamma on that joint only
 *             (see test AttackOnSetpointShiftsTorqueByKpGamma).
 * Input:      gains Gains; q, v Vec7; reference ReferencePoint; gravity Vec7 N*m; saturated Mask7
 *             pointer, set per joint when clamped, or nullptr.
 * Output:     Vec7 N*m.
 * Complexity: O(dof).
 * Hazards:    None.
 */
inline Vec7 computeTorque(const Gains& gains, const Vec7& q, const Vec7& v,
                          const ReferencePoint& reference, const Vec7& gravity,
                          Mask7* saturated = nullptr) {
    const Vec7 raw = gains.kp.cwiseProduct(reference.position - q) +
                     gains.kd.cwiseProduct(reference.velocity - v) + gravity;
    if (saturated != nullptr) {
        for (int i = 0; i < kDof; ++i) {
            (*saturated)(i) = raw(i) > gains.effort_limit(i) || raw(i) < -gains.effort_limit(i);
        }
    }
    return raw.cwiseMax(-gains.effort_limit).cwiseMin(gains.effort_limit);
}

/**
 * Purpose:    Torque to hold a fixed position (used while waiting, halted or starved of
 *             references).
 * Input:      gains Gains; q, v Vec7; hold_position Vec7 rad; gravity Vec7 N*m.
 * Output:     Vec7 N*m.
 * Complexity: O(dof).
 * Hazards:    None.
 */
inline Vec7 holdTorque(const Gains& gains, const Vec7& q, const Vec7& v, const Vec7& hold_position,
                       const Vec7& gravity) {
    return computeTorque(gains, q, v, ReferencePoint{hold_position, Vec7::Zero()}, gravity);
}

}  // namespace iiwa_control_law
