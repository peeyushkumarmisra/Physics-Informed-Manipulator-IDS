/**
 * @file reference_tracking_controller.hpp
 * What:  The ros2_control plugin. Claims the effort command and the position and velocity states of
 *        joint_a1..a7, subscribes to /robot/reference (after the MitM) and /ids/alarm, and
 *        publishes /robot/measurement every 10 ms. Real-time safe: the update loop never blocks
 *        (lock-free buffer in, real-time publisher out).
 * Core:  none
 * Shell: ReferenceTrackingController
 */

#pragma once

#include <atomic>
#include <controller_interface/controller_interface.hpp>
#include <cstdint>
#include <functional>
#include <hardware_interface/loaned_command_interface.hpp>
#include <hardware_interface/loaned_state_interface.hpp>
#include <memory>
#include <optional>
#include <rclcpp/rclcpp.hpp>
#include <realtime_tools/realtime_buffer.hpp>
#include <realtime_tools/realtime_publisher.hpp>
#include <std_msgs/msg/bool.hpp>
#include <string>
#include <vector>

#include "ids_interfaces/msg/joint_measurement.hpp"
#include "ids_interfaces/msg/joint_reference.hpp"
#include "iiwa_controllers/encoder_model.hpp"
#include "iiwa_controllers/params.hpp"
#include "iiwa_controllers/tracking_core.hpp"

namespace iiwa_controllers {

/** The reference-tracking controller; runs inside controller_manager at 1 kHz. */
class ReferenceTrackingController : public controller_interface::ControllerInterface {
  public:
    /**
     * Purpose:    Declares the parameters; their defaults equal the IDS's (see
     *             docs/CONFIGURATION.md). tick_clock is true in simulation; seed is set per run by
     *             the experiment launch; one measurement every 10 ticks is one IDS window every 10
     *             ms.
     * Input:      None.
     * Output:     CallbackReturn.
     * Complexity: O(parameters).
     * Hazards:    Returns ERROR when declaring a parameter throws.
     */
    controller_interface::CallbackReturn on_init() override;

    /**
     * Purpose:    The effort (torque) command of each joint.
     * Input:      None.
     * Output:     InterfaceConfiguration.
     * Complexity: O(dof).
     * Hazards:    None.
     */
    controller_interface::InterfaceConfiguration command_interface_configuration() const override;

    /**
     * Purpose:    The position and velocity of each joint.
     * Input:      None.
     * Output:     InterfaceConfiguration.
     * Complexity: O(dof).
     * Hazards:    None.
     */
    controller_interface::InterfaceConfiguration state_interface_configuration() const override;

    /**
     * Purpose:    Checks the parameters, builds the gravity model from /robot_description, checks
     *             the joint names, and creates the subscriptions (the reference from the network,
     *             which the MitM may have changed, and the latched IDS alarm) and the real-time
     *             publisher.
     * Input:      previous lifecycle State.
     * Output:     CallbackReturn.
     * Complexity: O(URDF size).
     * Hazards:    Returns ERROR for wrong list lengths, a missing description or mismatched joints.
     */
    controller_interface::CallbackReturn on_configure(
        const rclcpp_lifecycle::State& previous) override;

    /**
     * Purpose:    Claims the interfaces and starts a fresh timeline.
     * Input:      previous lifecycle State.
     * Output:     CallbackReturn.
     * Complexity: O(dof).
     * Hazards:    Returns ERROR when a joint interface is missing.
     */
    controller_interface::CallbackReturn on_activate(
        const rclcpp_lifecycle::State& previous) override;

    /**
     * Purpose:    Leaves zero torque behind when the controller stops.
     * Input:      previous lifecycle State.
     * Output:     CallbackReturn.
     * Complexity: O(dof).
     * Hazards:    A command that cannot be zeroed is logged, not fatal.
     */
    controller_interface::CallbackReturn on_deactivate(
        const rclcpp_lifecycle::State& previous) override;

    /**
     * Purpose:    One control tick (1 ms). In simulation, time is the first update plus n * 1 ms,
     *             exactly as Gazebo stepped (B19). A failed read skips the cycle and is reported,
     *             never ignored (current Jazzy API, B12). Missed deadlines and I/O failures are
     *             reported at most once per throttle period.
     * Input:      time rclcpp::Time; period rclcpp::Duration.
     * Output:     return_type.
     * Complexity: O(dof) plus one control step.
     * Hazards:    Never blocks; runs on the real-time thread.
     */
    controller_interface::return_type update(const rclcpp::Time& time,
                                             const rclcpp::Duration& period) override;

  private:
    /**
     * Purpose:    Sense, decide, actuate, and close the IDS window: the controller (and the IDS)
     *             only see the encoder's view of the arm; a new reference sample goes to the
     *             tracking core; every 10th tick the measurement is stamped with this tick's time,
     *             so the IDS replays the window up to exactly here, and a busy publisher defers the
     *             halt flag.
     * Input:      time rclcpp::Time; period rclcpp::Duration; q, v Vec7 true joint state.
     * Output:     None.
     * Complexity: O(dof) plus one control step.
     * Hazards:    A failed write is counted as an I/O failure.
     */
    void step(const rclcpp::Time& time, const rclcpp::Duration& period, const Vec7& q,
              const Vec7& v);

    using Reference = ids_interfaces::msg::JointReference;
    using Measurement = ids_interfaces::msg::JointMeasurement;

    std::vector<std::string> joints_;
    TrackingConfig tracking_config_;
    EncoderConfig encoder_config_;
    int decimation_ = params::reference_tracking_controller::measurement_decimation;
    std::optional<iiwa_control_law::RobotModel> model_;
    std::unique_ptr<TrackingCore> core_;
    std::unique_ptr<EncoderModel> encoder_;
    std::vector<std::reference_wrapper<hardware_interface::LoanedStateInterface>> position_states_;
    std::vector<std::reference_wrapper<hardware_interface::LoanedStateInterface>> velocity_states_;
    std::vector<std::reference_wrapper<hardware_interface::LoanedCommandInterface>>
        effort_commands_;
    realtime_tools::RealtimeBuffer<std::shared_ptr<Reference>> reference_buffer_;
    std::atomic<bool> alarm_{false};
    rclcpp::Subscription<Reference>::SharedPtr reference_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr alarm_sub_;
    rclcpp::Publisher<Measurement>::SharedPtr measurement_pub_;
    std::unique_ptr<realtime_tools::RealtimePublisher<Measurement>> measurement_rt_;
    MeasurementDecimator decimator_{params::reference_tracking_controller::measurement_decimation};
    TickClock tick_clock_;
    bool use_tick_clock_ = false;
    std::uint64_t last_seq_ = 0;
    bool have_seq_ = false;
    long reported_overruns_ = 0;
    long io_failures_ = 0;
    long reported_io_failures_ = 0;
};

}  // namespace iiwa_controllers
