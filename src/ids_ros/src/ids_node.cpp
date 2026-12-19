/**
 * @file ids_node.cpp
 * What:  The IDS node. Subscribes to /plc/reference (the trusted tap of the PLC stream),
 *        /robot/measurement and, if no model file is given, /robot_description (once). Publishes
 *        <ns>/status (IdsStatus, one per window) and <ns>/alarm (Bool, transient-local so late
 *        joiners such as the controller get the current state); service <ns>/reset clears a latched
 *        alarm. The IDS reads the reference on the trusted side, before the network the attacker
 *        controls, and runs on simulation time, so its timing matches the controller tick for tick.
 *        Two instances run side by side: /ids (v2) and /ids_thesis (dissertation).
 * Core:  maskString
 * Shell: toRos, fromRos, readFile, IdsNode, main
 */

#include <chrono>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <sstream>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <stdexcept>
#include <string>

#include "ids_core/calibration.hpp"
#include "ids_core/ids_pipeline.hpp"
#include "ids_interfaces/msg/ids_status.hpp"
#include "ids_interfaces/msg/joint_measurement.hpp"
#include "ids_interfaces/msg/joint_reference.hpp"
#include "ids_ros/conversions.hpp"
#include "ids_ros/parameters.hpp"
#include "ids_ros/params.hpp"

namespace ids_ros {

namespace {

using ids_interfaces::msg::IdsStatus;
using ids_interfaces::msg::JointMeasurement;
using ids_interfaces::msg::JointReference;

/**
 * Purpose:    A table parameter value as a ROS parameter value.
 * Input:      v ParameterValue.
 * Output:     rclcpp::ParameterValue.
 * Complexity: O(size).
 * Hazards:    None.
 */
rclcpp::ParameterValue toRos(const ParameterValue& v) {
    return std::visit([](const auto& x) { return rclcpp::ParameterValue(x); }, v);
}

/**
 * Purpose:    A ROS parameter as a table parameter value; integer arrays become double lists.
 * Input:      p rclcpp::Parameter.
 * Output:     ParameterValue.
 * Complexity: O(size).
 * Hazards:    Throws std::invalid_argument for other parameter types.
 */
ParameterValue fromRos(const rclcpp::Parameter& p) {
    switch (p.get_type()) {
        case rclcpp::ParameterType::PARAMETER_BOOL:
            return p.as_bool();
        case rclcpp::ParameterType::PARAMETER_INTEGER:
            return static_cast<std::int64_t>(p.as_int());
        case rclcpp::ParameterType::PARAMETER_DOUBLE:
            return p.as_double();
        case rclcpp::ParameterType::PARAMETER_STRING:
            return p.as_string();
        case rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY:
            return p.as_double_array();
        case rclcpp::ParameterType::PARAMETER_INTEGER_ARRAY: {
            const auto a = p.as_integer_array();
            return std::vector<double>(a.begin(), a.end());
        }
        default:
            throw std::invalid_argument("unsupported type for parameter " + p.get_name());
    }
}

/**
 * Purpose:    Reads a model file.
 * Input:      path string.
 * Output:     std::string.
 * Complexity: O(file size).
 * Hazards:    Throws std::runtime_error when the file cannot be read.
 */
std::string readFile(const std::string& path) {
    std::ifstream f(path);
    if (!f) {
        throw std::runtime_error("cannot read model file: " + path);
    }
    std::stringstream ss;
    ss << f.rdbuf();
    return ss.str();
}

/**
 * Purpose:    Joints as a 7-character mask for log lines, a1 first (0001000 is a4).
 * Input:      m Mask7.
 * Output:     std::string.
 * Complexity: O(dof).
 * Hazards:    None.
 */
std::string maskString(const ids_core::Mask7& m) {
    std::string s;
    for (int i = 0; i < ids_core::kDof; ++i) {
        s += m(i) ? '1' : '0';
    }
    return s;
}

}  // namespace

/** The IDS node. All work happens in the message callbacks; there is no timer. */
class IdsNode : public rclcpp::Node {
  public:
    /**
     * Purpose:    Declares the IDS parameters and the node settings (run_mode, calibration_file,
     *             durations; not part of the fingerprint), creates the topics and the reset
     *             service, and starts from a model file or waits for /robot_description, the
     *             description Gazebo spawned. Status and stream topics are reliable, since a lost
     *             window would leave a gap in the replayed timeline.
     * Input:      options rclcpp::NodeOptions.
     * Output:     None.
     * Complexity: O(parameters).
     * Hazards:    Throws std::invalid_argument for a bad run_mode, an empty calibration_file or
     *             invalid IDS parameters.
     */
    explicit IdsNode(const rclcpp::NodeOptions& options = rclcpp::NodeOptions())
        : Node("ids_node", options) {
        rcl_interfaces::msg::ParameterDescriptor flexible;
        flexible.dynamic_typing = true;
        ParameterMap values;
        for (const auto& [name, value] : defaultParameters()) {
            declare_parameter(name, toRos(value), flexible);
            values[name] = fromRos(get_parameter(name));
        }
        config_ = configFromParameters(values);
        run_mode_ = declare_parameter<std::string>("run_mode", "armed");
        calibration_file_ = declare_parameter<std::string>("calibration_file", "");
        calibration_duration_ = declare_parameter<double>("calibration_duration",
                                                          params::ids_node::calibration_duration_s);
        arm_after_calibration_ = declare_parameter<bool>("arm_after_calibration", false);
        exit_after_calibration_ = declare_parameter<bool>("exit_after_calibration", false);
        warmup_ = declare_parameter<double>("warmup", params::ids_node::warmup_s);
        const std::string model_urdf = declare_parameter<std::string>("model_urdf", "");
        if (run_mode_ != "armed" && run_mode_ != "calibrate") {
            throw std::invalid_argument("run_mode must be 'armed' or 'calibrate'");
        }
        if (calibration_file_.empty()) {
            throw std::invalid_argument("calibration_file must be set");
        }

        alarm_pub_ = create_publisher<std_msgs::msg::Bool>(
            "alarm", rclcpp::QoS(1).reliable().transient_local());
        status_pub_ = create_publisher<IdsStatus>(
            "status", rclcpp::QoS(testbed::ros::stream_qos_depth).reliable());
        reset_srv_ = create_service<std_srvs::srv::Trigger>(
            "reset", [this](const std::shared_ptr<std_srvs::srv::Trigger::Request>,
                            std::shared_ptr<std_srvs::srv::Trigger::Response> response) {
                onReset(*response);
            });
        const auto stream = rclcpp::QoS(testbed::ros::stream_qos_depth).reliable();
        reference_sub_ = create_subscription<JointReference>(
            "/plc/reference", stream,
            [this](JointReference::ConstSharedPtr msg) { onReference(*msg); });
        measurement_sub_ = create_subscription<JointMeasurement>(
            "/robot/measurement", stream,
            [this](JointMeasurement::ConstSharedPtr msg) { onMeasurement(*msg); });
        publishAlarm(false);
        if (!model_urdf.empty()) {
            start(readFile(model_urdf));
        } else {
            description_sub_ = create_subscription<std_msgs::msg::String>(
                "/robot_description", rclcpp::QoS(1).reliable().transient_local(),
                [this](std_msgs::msg::String::ConstSharedPtr msg) {
                    if (!pipeline_) {
                        start(msg->data);
                    }
                });
            RCLCPP_INFO(get_logger(), "waiting for /robot_description");
        }
    }

  private:
    /**
     * Purpose:    Builds the pipeline for a robot description, then calibrates or arms from the
     *             file. Called again when a new run restarts simulation time; a new run does not
     *             inherit the previous run's latched alarm (B15).
     * Input:      urdf string.
     * Output:     None.
     * Complexity: O(URDF size).
     * Hazards:    A model or calibration error puts the node in fault and logs it instead of
     *             throwing.
     */
    void start(const std::string& urdf) {
        urdf_ = urdf;
        fault_ = false;
        publishAlarm(false);
        have_reference_ = false;
        last_reference_seq_ = 0;
        first_reference_stamp_ = -1.0;
        last_stamp_ = -1.0;
        calibration_first_stamp_ = -1.0;
        try {
            pipeline_ = std::make_unique<ids_core::IdsPipeline>(config_, urdf);
        } catch (const std::exception& e) {
            pipeline_.reset();
            fault_ = true;
            RCLCPP_ERROR(get_logger(), "cannot build the IDS model: %s", e.what());
            return;
        }
        RCLCPP_INFO(get_logger(), "model fingerprint %s", pipeline_->fingerprint().c_str());
        if (run_mode_ == "calibrate") {
            pipeline_->startCalibration();
            RCLCPP_INFO(get_logger(), "calibrating for %.1f s of sim time after a %.1f s warm-up",
                        calibration_duration_, warmup_);
            return;
        }
        try {
            pipeline_->arm(ids_core::loadCalibration(calibration_file_));
            const auto& cal = pipeline_->calibration();
            RCLCPP_INFO(get_logger(), "armed from %s: limit %.3f, slow limit %.3f",
                        calibration_file_.c_str(), cal.limit, cal.slow_limit);
        } catch (const std::exception& e) {
            fault_ = true;
            RCLCPP_ERROR(get_logger(), "refusing to arm: %s", e.what());
        }
    }

    /**
     * Purpose:    Keeps a trusted reference for the model; old or repeated sequence numbers are
     *             dropped.
     * Input:      msg JointReference.
     * Output:     None.
     * Complexity: O(1).
     * Hazards:    Ignored until the pipeline exists.
     */
    void onReference(const JointReference& msg) {
        if (!pipeline_) {
            return;
        }
        if (have_reference_ && msg.seq <= last_reference_seq_) {
            return;
        }
        const double stamp = rclcpp::Time(msg.header.stamp).seconds();
        pipeline_->addReference(toReferenceSample(msg, stamp));
        if (!have_reference_) {
            first_reference_stamp_ = stamp;
            have_reference_ = true;
        }
        last_reference_seq_ = msg.seq;
    }

    /**
     * Purpose:    One measurement is one IDS window: process it, publish the status and update the
     *             alarm (true while alarming or latched). Simulation time going backwards means a
     *             new run, and the IDS is rebuilt; windows in the start-up warm-up after the first
     *             reference are skipped.
     * Input:      msg JointMeasurement.
     * Output:     None.
     * Complexity: One pipeline window.
     * Hazards:    Ignored until the first reference arrives.
     */
    void onMeasurement(const JointMeasurement& msg) {
        if (!pipeline_ || !have_reference_) {
            return;
        }
        const double stamp = rclcpp::Time(msg.header.stamp).seconds();
        if (last_stamp_ >= 0.0 && stamp < last_stamp_ - 1.0) {
            RCLCPP_WARN(get_logger(), "sim time jumped back by %.2f s; restarting the IDS",
                        last_stamp_ - stamp);
            start(urdf_);
            return;
        }
        if (stamp < first_reference_stamp_ + warmup_) {
            return;
        }
        last_stamp_ = stamp;
        const auto t0 = std::chrono::steady_clock::now();
        const ids_core::IdsOutput& out = pipeline_->process(toMeasurement(msg, stamp));
        const double us =
            std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0)
                .count();
        IdsStatus status;
        status.header.stamp = msg.header.stamp;
        fillStatus(out, us, status);
        if (fault_) {
            status.mode = IdsStatus::MODE_FAULT;
        }
        status_pub_->publish(status);
        if (!out.valid) {
            return;
        }
        if (out.mode == ids_core::Mode::kCalibrating) {
            handleCalibration(stamp);
            return;
        }
        const bool alarm = out.alarm || out.latched;
        if (alarm && !alarm_state_) {
            RCLCPP_WARN(get_logger(),
                        "ALARM at t=%.3f s: primary joint a%d, physics %s, command %s", stamp,
                        out.primary_joint + 1, maskString(out.physics_alarm).c_str(),
                        maskString(out.command_alarm).c_str());
        }
        if (alarm != alarm_state_) {
            publishAlarm(alarm);
        }
    }

    /**
     * Purpose:    After calibration_duration of simulation time: computes the calibration, saves
     *             it, then arms or exits as configured (the calibration launch exits).
     * Input:      stamp double s.
     * Output:     None.
     * Complexity: O(samples) plus the limit simulation, once.
     * Hazards:    A calibration or save error is logged and puts the node in fault; exiting shuts
     *             rclcpp down.
     */
    void handleCalibration(double stamp) {
        if (calibration_first_stamp_ < 0.0) {
            calibration_first_stamp_ = stamp;
        }
        if (stamp - calibration_first_stamp_ < calibration_duration_) {
            return;
        }
        try {
            const ids_core::Calibration cal = pipeline_->finishCalibration();
            const auto parent = std::filesystem::path(calibration_file_).parent_path();
            if (!parent.empty()) {
                std::filesystem::create_directories(parent);
            }
            ids_core::saveCalibration(cal, calibration_file_);
            RCLCPP_INFO(
                get_logger(),
                "calibration saved to %s: %ld samples over %.1f s, limit %.3f, slow limit %.3f",
                calibration_file_.c_str(), cal.samples, cal.duration_s, cal.limit, cal.slow_limit);
            if (arm_after_calibration_) {
                pipeline_->arm(cal);
                RCLCPP_INFO(get_logger(), "armed with the new calibration");
            }
        } catch (const std::exception& e) {
            fault_ = true;
            RCLCPP_ERROR(get_logger(), "calibration failed: %s", e.what());
        }
        if (exit_after_calibration_) {
            rclcpp::shutdown();
        }
    }

    /**
     * Purpose:    Operator reset: clears the alarm and restarts detection after the warm-up.
     * Input:      response Trigger response, filled.
     * Output:     None.
     * Complexity: O(dof).
     * Hazards:    Refused unless armed.
     */
    void onReset(std_srvs::srv::Trigger::Response& response) {
        if (!pipeline_ || pipeline_->mode() != ids_core::Mode::kArmed) {
            response.success = false;
            response.message = "IDS is not armed";
            return;
        }
        pipeline_->resetAlarm();
        publishAlarm(false);
        response.success = true;
        response.message = "alarm reset";
        RCLCPP_INFO(get_logger(), "alarm reset");
    }

    /**
     * Purpose:    Publishes the alarm state and remembers it.
     * Input:      alarm bool.
     * Output:     None.
     * Complexity: O(1).
     * Hazards:    None.
     */
    void publishAlarm(bool alarm) {
        alarm_state_ = alarm;
        std_msgs::msg::Bool msg;
        msg.data = alarm;
        alarm_pub_->publish(msg);
    }

    ids_core::IdsConfig config_;
    std::unique_ptr<ids_core::IdsPipeline> pipeline_;
    std::string urdf_;
    std::string run_mode_;
    std::string calibration_file_;
    double calibration_duration_ = params::ids_node::calibration_duration_s;
    double warmup_ = params::ids_node::warmup_s;
    bool arm_after_calibration_ = false;
    bool exit_after_calibration_ = false;
    bool fault_ = false;
    bool alarm_state_ = false;
    bool have_reference_ = false;
    std::uint64_t last_reference_seq_ = 0;
    double first_reference_stamp_ = -1.0;
    double last_stamp_ = -1.0;
    double calibration_first_stamp_ = -1.0;
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr alarm_pub_;
    rclcpp::Publisher<IdsStatus>::SharedPtr status_pub_;
    rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_srv_;
    rclcpp::Subscription<JointReference>::SharedPtr reference_sub_;
    rclcpp::Subscription<JointMeasurement>::SharedPtr measurement_sub_;
    rclcpp::Subscription<std_msgs::msg::String>::SharedPtr description_sub_;
};

}  // namespace ids_ros

/**
 * Purpose:    Runs the node; exceptions at start-up (bad parameters, missing file) end it with a
 *             clear error.
 * Input:      argc, argv.
 * Output:     int exit code, 1 after an exception.
 * Complexity: Runs until shutdown.
 * Hazards:    None.
 */
int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    int code = 0;
    try {
        rclcpp::spin(std::make_shared<ids_ros::IdsNode>());
    } catch (const std::exception& e) {
        RCLCPP_FATAL(rclcpp::get_logger("ids_node"), "%s", e.what());
        code = 1;
    }
    rclcpp::shutdown();
    return code;
}
