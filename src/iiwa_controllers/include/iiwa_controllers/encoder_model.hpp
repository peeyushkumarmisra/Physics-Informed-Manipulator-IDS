/**
 * @file encoder_model.hpp
 * What:  What a real joint sensor would report: positions are rounded to a 20-bit encoder step
 *        (about 6e-6 rad) and velocities get seeded Gaussian noise. Gazebo's joint states are
 *        perfect; without sensor noise the IDS would be tested against an unrealistically clean
 *        signal. The run's seed changes the noise, so repeated runs are independent.
 * Core:  EncoderConfig, EncoderModel
 * Shell: none
 */

#pragma once

#include <cmath>
#include <cstdint>
#include <numbers>
#include <random>

#include "iiwa_control_law/types.hpp"
#include "iiwa_controllers/params.hpp"

namespace iiwa_controllers {

/** Resolution, velocity noise and seed. */
// TYPED
struct EncoderConfig {
    int position_bits = params::encoder_model::position_bits;
    double velocity_noise = params::encoder_model::velocity_noise_rad_s;
    std::uint64_t seed = 1;
};

/** Turns the true joint state into the measured one. */
class EncoderModel {
  public:
    /**
     * Purpose:    Sets the step size from the bit count and seeds the noise.
     * Input:      config EncoderConfig; position_bits <= 0 turns rounding off.
     * Output:     None.
     * Complexity: O(1).
     * Hazards:    None.
     */
    explicit EncoderModel(const EncoderConfig& config)
        : resolution_(config.position_bits > 0
                          ? 2.0 * std::numbers::pi / std::ldexp(1.0, config.position_bits)
                          : 0.0),
          noise_(config.velocity_noise),
          rng_(config.seed),
          normal_(0.0, 1.0) {}

    /** The position step in rad, 0 when rounding is off. */
    double resolution() const { return resolution_; }

    /**
     * Purpose:    Turns the true joint state into the measured one.
     * Input:      q, v Vec7 true; qm, vm Vec7, written.
     * Output:     None.
     * Complexity: O(dof).
     * Hazards:    Advances the random generator, so the call order changes the noise.
     */
    void sense(const iiwa_control_law::Vec7& q, const iiwa_control_law::Vec7& v,
               iiwa_control_law::Vec7& qm, iiwa_control_law::Vec7& vm) {
        for (int i = 0; i < iiwa_control_law::kDof; ++i) {
            qm(i) = resolution_ > 0.0 ? std::round(q(i) / resolution_) * resolution_ : q(i);
            vm(i) = noise_ > 0.0 ? v(i) + noise_ * normal_(rng_) : v(i);
        }
    }

  private:
    double resolution_;
    double noise_;
    std::mt19937_64 rng_;
    std::normal_distribution<double> normal_;
};

}  // namespace iiwa_controllers
