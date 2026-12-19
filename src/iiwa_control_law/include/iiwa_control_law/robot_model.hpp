/**
 * @file robot_model.hpp
 * What:  Rigid-body model of the iiwa (Pinocchio): gravity, forward and inverse dynamics, mass
 *        matrix and their derivatives for the 7-joint arm, plus the workpiece held in the gripper.
 *        The controller needs gravity compensation, and the IDS needs the full dynamics (and their
 *        derivatives for the Kalman filter) to predict motion. All buffers are allocated once, so
 *        calls are safe inside a real-time loop.
 * Core:  Payload, defaultPayload, RobotModel
 * Shell: RobotModel::fromUrdfFile
 */

#pragma once

#include <Eigen/Core>
#include <array>
#include <pinocchio/multibody/data.hpp>
#include <pinocchio/multibody/model.hpp>
#include <string>

#include "iiwa_control_law/params.hpp"
#include "iiwa_control_law/types.hpp"

namespace iiwa_control_law {

/** Workpiece in the gripper: mass, centre of mass and inertia in the flange frame. */
// TYPED
struct Payload {
    double mass = 0.0;
    Eigen::Vector3d com = Eigen::Vector3d::Zero();
    Eigen::Matrix3d inertia = Eigen::Matrix3d::Zero();
};

/**
 * Purpose:    The 5 kg, 0.1 m cube of the experiments, held with its centre 0.204 m along the
 *             link_7 axis; the simulation spawns exactly this cube.
 * Input:      None.
 * Output:     Payload.
 * Complexity: O(1).
 * Hazards:    None.
 */
inline Payload defaultPayload() {
    Payload p;
    p.mass = testbed::payload::mass_kg;
    p.com = Eigen::Vector3d(testbed::payload::com_m[0], testbed::payload::com_m[1],
                            testbed::payload::com_m[2]);
    p.inertia = Eigen::Matrix3d::Identity() * testbed::payload::inertia_kgm2;
    return p;
}

/** Thin wrapper around a Pinocchio model of the 7-joint arm. */
class RobotModel {
  public:
    /**
     * Purpose:    Builds the model from URDF text.
     * Input:      urdf string; tip_joint name.
     * Output:     RobotModel.
     * Complexity: O(URDF size).
     * Hazards:    Throws std::runtime_error unless it is a 7-DoF serial arm with the tip joint.
     */
    static RobotModel fromUrdfString(const std::string& urdf,
                                     const std::string& tip_joint = "joint_a7");

    /**
     * Purpose:    Builds the model from a URDF file.
     * Input:      path string; tip_joint name.
     * Output:     RobotModel.
     * Complexity: O(file size).
     * Hazards:    Throws when the file cannot be read or is not the 7-DoF arm.
     */
    static RobotModel fromUrdfFile(const std::string& path,
                                   const std::string& tip_joint = "joint_a7");

    /**
     * Purpose:    Adds (or removes) the workpiece: merged into the inertia of the last link, so
     *             every algorithm sees the arm plus the workpiece.
     * Input:      payload Payload; mass 0 removes it.
     * Output:     None.
     * Complexity: O(1).
     * Hazards:    None.
     */
    void setPayload(const Payload& payload);
    /** The payload in use. */
    const Payload& payload() const { return payload_; }

    /**
     * Purpose:    Gravity torque at a configuration (RNEA with zero velocity and acceleration).
     * Input:      q Vec7 rad.
     * Output:     Vec7 N*m.
     * Complexity: O(dof).
     * Hazards:    None.
     */
    Vec7 gravity(const Vec7& q);

    /**
     * Purpose:    Derivative of the gravity torque with respect to q.
     * Input:      q Vec7 rad; dg_dq Mat7, written.
     * Output:     None.
     * Complexity: O(dof^2).
     * Hazards:    None.
     */
    void gravityDerivative(const Vec7& q, Mat7& dg_dq);

    /**
     * Purpose:    Joint accelerations for applied torques (ABA).
     * Input:      q, v Vec7; tau Vec7 N*m.
     * Output:     Vec7 rad/s^2.
     * Complexity: O(dof).
     * Hazards:    None.
     */
    Vec7 forwardDynamics(const Vec7& q, const Vec7& v, const Vec7& tau);

    /**
     * Purpose:    Derivatives of the accelerations with respect to q and v, and the inverse mass
     *             matrix, used to linearise the closed loop for the Kalman filter. Pinocchio fills
     *             only the upper triangle of the inverse mass matrix; it is mirrored.
     * Input:      q, v, tau Vec7; da_dq, da_dv, minv Mat7, written.
     * Output:     None.
     * Complexity: O(dof^2).
     * Hazards:    None.
     */
    void forwardDynamicsDerivatives(const Vec7& q, const Vec7& v, const Vec7& tau, Mat7& da_dq,
                                    Mat7& da_dv, Mat7& minv);

    /**
     * Purpose:    Torques for given accelerations (RNEA).
     * Input:      q, v, a Vec7.
     * Output:     Vec7 N*m.
     * Complexity: O(dof).
     * Hazards:    None.
     */
    Vec7 inverseDynamics(const Vec7& q, const Vec7& v, const Vec7& a);

    /**
     * Purpose:    The joint-space mass matrix (CRBA), made symmetric.
     * Input:      q Vec7 rad.
     * Output:     Mat7.
     * Complexity: O(dof^2).
     * Hazards:    None.
     */
    Mat7 massMatrix(const Vec7& q);

    /** The names of the 7 joints, base first. */
    const std::array<std::string, kDof>& jointNames() const { return joint_names_; }
    /** The effort limits from the URDF. */
    Vec7 effortLimits() const { return effort_limits_; }
    /** The lower position limits from the URDF. */
    Vec7 lowerLimits() const { return lower_limits_; }
    /** The upper position limits from the URDF. */
    Vec7 upperLimits() const { return upper_limits_; }
    /** The Pinocchio model. */
    const pinocchio::Model& model() const { return model_; }

  private:
    /**
     * Purpose:    Wraps a parsed model, refusing anything that is not the 7-joint arm the IDS was
     *             designed for, and allocates the work buffers once.
     * Input:      model pinocchio::Model; tip_joint name.
     * Output:     None.
     * Complexity: O(joints).
     * Hazards:    Throws std::runtime_error for another arm or a missing tip joint.
     */
    RobotModel(pinocchio::Model model, const std::string& tip_joint);

    pinocchio::Model model_;
    pinocchio::Data data_;
    pinocchio::JointIndex tip_;
    pinocchio::Inertia tip_inertia_;
    Payload payload_;
    std::array<std::string, kDof> joint_names_;
    Vec7 effort_limits_;
    Vec7 lower_limits_;
    Vec7 upper_limits_;
    Eigen::VectorXd tau_buffer_;
    Eigen::MatrixXd partial_dq_;
    Eigen::MatrixXd partial_dv_;
    Eigen::MatrixXd partial_dtau_;
};

}  // namespace iiwa_control_law
