/**
 * @file motor_diagnostics_node.cpp
 * @brief Real-time motor health monitoring for STS servo motor chains
 *
 * Monitors motor temperature, voltage, current, and detects internal stalls
 * by analyzing state interface feedback from ros2_control.
 */

#include <rclcpp/rclcpp.hpp>
#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <diagnostic_msgs/msg/diagnostic_status.hpp>
#include <diagnostic_msgs/msg/key_value.hpp>
#ifndef STS_USE_DYNAMIC_JOINT_STATES
#include <control_msgs/msg/float64_values.hpp>
#include <control_msgs/msg/keys.hpp>
#else
#include <control_msgs/msg/dynamic_joint_state.hpp>
#endif
#include <map>
#include <string>
#include <vector>
#include <unordered_map>
#include <memory>
#include <cstdio>

/**
 * @class MotorDiagnosticsNode
 * @brief Node for monitoring motor health and detecting failure conditions
 *
 * Publishes diagnostic messages when motors exceed temperature, voltage, current, or stall
 * thresholds. The state_topic parameter selects the broadcaster prefix or the Humble state topic.
 */
class MotorDiagnosticsNode : public rclcpp::Node {
public:
  /**
   * @brief Constructor - initializes parameters and creates pub/sub
   */
  MotorDiagnosticsNode() : Node("motor_diagnostics_node") {
    // Declare parameters with defaults
    this->declare_parameter("effort_threshold", 0.5);
    this->declare_parameter("current_threshold", 1.5);
    this->declare_parameter("voltage_min", 6.0);
    this->declare_parameter("voltage_max", 14.0);
    this->declare_parameter("temp_warn", 60.0);
    this->declare_parameter("temp_error", 75.0);
    this->declare_parameter("current_max", 3.0);
#ifndef STS_USE_DYNAMIC_JOINT_STATES
    this->declare_parameter("state_topic", "state_interfaces_broadcaster");
#else
    this->declare_parameter("state_topic", "dynamic_joint_states");
#endif
    this->declare_parameter("frame_id", "base_link");

    // Get parameters
    effort_threshold_ = this->get_parameter("effort_threshold").as_double();
    current_threshold_ = this->get_parameter("current_threshold").as_double();
    voltage_min_ = this->get_parameter("voltage_min").as_double();
    voltage_max_ = this->get_parameter("voltage_max").as_double();
    temp_warn_ = this->get_parameter("temp_warn").as_double();
    temp_error_ = this->get_parameter("temp_error").as_double();
    current_max_ = this->get_parameter("current_max").as_double();
    const std::string state_topic = this->get_parameter("state_topic").as_string();
    frame_id_ = this->get_parameter("frame_id").as_string();

#ifndef STS_USE_DYNAMIC_JOINT_STATES
    // names is latched (transient local) and published once; values stream at the controller rate
    names_sub_ = this->create_subscription<control_msgs::msg::Keys>(
        state_topic + "/names", rclcpp::QoS(1).reliable().transient_local(),
        std::bind(&MotorDiagnosticsNode::names_callback, this, std::placeholders::_1));
    values_sub_ = this->create_subscription<control_msgs::msg::Float64Values>(
        state_topic + "/values", rclcpp::SensorDataQoS(),
        std::bind(&MotorDiagnosticsNode::values_callback, this, std::placeholders::_1));
#else
    states_sub_ = this->create_subscription<control_msgs::msg::DynamicJointState>(
        state_topic, rclcpp::SensorDataQoS(),
        std::bind(&MotorDiagnosticsNode::states_callback, this, std::placeholders::_1));
#endif

    // Create publisher. Reliable, not SensorDataQoS - this carries stall/overheat/overcurrent
    // warnings, not a high-rate sensor stream, and a best-effort warning is a warning that can
    // silently vanish. Matches bno055_diagnostics' QoS for the same /diagnostics topic.
    diagnostics_pub_ = this->create_publisher<diagnostic_msgs::msg::DiagnosticArray>(
        "diagnostics", rclcpp::SystemDefaultsQoS());

    RCLCPP_INFO(this->get_logger(), "Motor diagnostics node started");
    RCLCPP_INFO(this->get_logger(),
                "Stall thresholds - Effort: %.2fNm, Current: %.2fA",
                effort_threshold_, current_threshold_);
  }

private:
  double effort_threshold_; // Effort threshold for stall detection (N⋅m)
  double current_threshold_; // Current threshold for stall detection (A)
  double voltage_min_; // Minimum acceptable voltage (V)
  double voltage_max_; // Maximum acceptable voltage (V)
  double temp_warn_; // Temperature warning threshold (°C)
  double temp_error_; // Temperature error threshold (°C)
  double current_max_; // Maximum current limit (A)

  using JointValues = std::map<std::string, std::unordered_map<std::string, double>>;
  std::string frame_id_;  // Header frame of the diagnostics, prefixed per robot namespace
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_pub_; // Publisher for diagnostic messages

#ifndef STS_USE_DYNAMIC_JOINT_STATES
  rclcpp::Subscription<control_msgs::msg::Keys>::SharedPtr names_sub_;
  rclcpp::Subscription<control_msgs::msg::Float64Values>::SharedPtr values_sub_;
  std::vector<std::string> keys_;

  /**
   * @brief Store the key list published by state_interfaces_broadcaster
   * @param msg Keys of the form "<joint>/<interface>"
   */
  void names_callback(const control_msgs::msg::Keys::SharedPtr msg) {
    keys_ = msg->keys;
  }

  /**
   * @brief Process state interface values and publish diagnostics
   * @param msg Values in the same order as the latest keys
   */
  void values_callback(const control_msgs::msg::Float64Values::SharedPtr msg) {
    if (keys_.empty() || msg->values.size() != keys_.size()) return;

    // Group "<joint>/<interface>" into per-joint maps, keeping joint order of first appearance
    std::vector<std::string> joint_order;
    JointValues joints;
    for (size_t i = 0; i < keys_.size(); ++i) {
      const auto slash = keys_[i].rfind('/');
      if (slash == std::string::npos) continue;
      const std::string joint = keys_[i].substr(0, slash);
      if (!joints.count(joint)) joint_order.push_back(joint);
      joints[joint][keys_[i].substr(slash + 1)] = msg->values[i];
    }

    publish_diagnostics(joint_order, joints);
  }
#else
  rclcpp::Subscription<control_msgs::msg::DynamicJointState>::SharedPtr states_sub_;

  void states_callback(const control_msgs::msg::DynamicJointState::SharedPtr msg) {
    if (msg->joint_names.size() != msg->interface_values.size()) return;

    std::vector<std::string> joint_order;
    JointValues joints;
    for (size_t i = 0; i < msg->joint_names.size(); ++i) {
      const auto & state = msg->interface_values[i];
      if (state.interface_names.size() != state.values.size()) continue;

      const auto & joint = msg->joint_names[i];
      auto [entry, inserted] = joints.try_emplace(joint);
      if (inserted) joint_order.push_back(joint);
      for (size_t k = 0; k < state.values.size(); ++k) {
        entry->second[state.interface_names[k]] = state.values[k];
      }
    }

    if (!joint_order.empty()) publish_diagnostics(joint_order, joints);
  }
#endif

  void publish_diagnostics(const std::vector<std::string> & joint_order, const JointValues & joints) {
    auto diagnostics = std::make_shared<diagnostic_msgs::msg::DiagnosticArray>();
    diagnostics->header.stamp = this->now();
    diagnostics->header.frame_id = frame_id_;

    for (const auto& joint_name : joint_order) {
      const auto& values_dict = joints.at(joint_name);
      auto status = diagnostic_msgs::msg::DiagnosticStatus();
      // name, not just hardware_id: diagnostic_aggregator's GenericAnalyzer matches
      // (startswith/contains/regex) only against DiagnosticStatus.name, never hardware_id -
      // an unset name can't be grouped by any analyzer config.
      status.name = "Motor: " + joint_name;
      status.hardware_id = joint_name;
      status.level = diagnostic_msgs::msg::DiagnosticStatus::OK;

      status.values.reserve(values_dict.size());
      for (const auto& [key, value] : values_dict) {
        diagnostic_msgs::msg::KeyValue kv;
        kv.key = key;
        kv.value = std::to_string(value);
        status.values.push_back(std::move(kv));
      }

      // Run health checks
      check_temperature(status, values_dict);
      check_voltage(status, values_dict);
      check_overcurrent(status, values_dict);
      check_stalls(status, values_dict);

      diagnostics->status.push_back(std::move(status));
    }

    diagnostics_pub_->publish(*diagnostics);
  }

  /**
   * @brief Check motor temperature against warning and error thresholds
   * @param status Diagnostic status to update
   * @param values_dict Map of interface names to values
   */
  void check_temperature(diagnostic_msgs::msg::DiagnosticStatus& status,
                          const std::unordered_map<std::string, double>& values_dict) {
    auto temp_it = values_dict.find("temperature");
    if (temp_it == values_dict.end()) {
      return;
    }

    double temp = temp_it->second;
    if (temp > temp_error_) {
      status.level = diagnostic_msgs::msg::DiagnosticStatus::ERROR;
      status.message = "Critical temperature: " + std::to_string(temp) + "°C";
    } else if (temp > temp_warn_) {
      if (status.level < diagnostic_msgs::msg::DiagnosticStatus::WARN) {
        status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
        status.message = "High temperature: " + std::to_string(temp) + "°C";
      }
    }
  }

  /**
   * @brief Check motor voltage is within acceptable range
   * @param status Diagnostic status to update
   * @param values_dict Map of interface names to values
   */
  void check_voltage(diagnostic_msgs::msg::DiagnosticStatus& status,
                     const std::unordered_map<std::string, double>& values_dict) {
    auto voltage_it = values_dict.find("voltage");
    if (voltage_it == values_dict.end()) {
      return;
    }

    double voltage = voltage_it->second;
    if (voltage < voltage_min_) {
      if (status.level < diagnostic_msgs::msg::DiagnosticStatus::WARN) {
        status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
        status.message = "Low voltage: " + std::to_string(voltage) + "V";
      }
    } else if (voltage > voltage_max_) {
      if (status.level < diagnostic_msgs::msg::DiagnosticStatus::WARN) {
        status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
        status.message = "Voltage above acceptable limit: " + std::to_string(voltage) + "V";
      }
    }
  }

  /**
   * @brief Check for overcurrent conditions
   * @param status Diagnostic status to update
   * @param values_dict Map of interface names to values
   */
  void check_overcurrent(diagnostic_msgs::msg::DiagnosticStatus& status,
                         const std::unordered_map<std::string, double>& values_dict) {
    auto current_it = values_dict.find("current");
    if (current_it == values_dict.end()) {
      return;
    }

    double current = current_it->second;
    if (std::abs(current) > current_max_) {
      if (status.level < diagnostic_msgs::msg::DiagnosticStatus::WARN) {
        status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
        status.message = "Overcurrent: " + std::to_string(current) + "A (max: " + std::to_string(current_max_) + "A)";
      }
    }
  }

  /**
   * @brief Detect internal motor stalls (motor stopped with high effort/current)
   * @param status Diagnostic status to update
   * @param values_dict Map of interface names to values
   */
  void check_stalls(diagnostic_msgs::msg::DiagnosticStatus& status,
                    const std::unordered_map<std::string, double>& values_dict) {
    // Get values
    auto is_moving_it = values_dict.find("is_moving");
    if (is_moving_it == values_dict.end()) {
      return;
    }

    double is_moving = is_moving_it->second;
    double effort = values_dict.count("effort") ? values_dict.at("effort") : 0.0;
    double current = values_dict.count("current") ? values_dict.at("current") : 0.0;

    // INTERNAL STALL: Motor stopped but high effort/current
    if (std::abs(is_moving) < 0.1) {
      bool high_effort = std::abs(effort) > effort_threshold_;
      bool high_current = std::abs(current) > current_threshold_;

      if (high_effort || high_current) {
        if (status.level < diagnostic_msgs::msg::DiagnosticStatus::WARN) {
          status.level = diagnostic_msgs::msg::DiagnosticStatus::WARN;
          if (high_effort && high_current) {
            status.message = "Internal stall: effort " + std::to_string(effort) + "Nm, current " + std::to_string(current) + "A but motor stopped";
          } else if (high_effort) {
            status.message = "Internal stall: effort " + std::to_string(effort) + "Nm but motor stopped";
          } else {
            status.message = "Internal stall: current " + std::to_string(current) + "A but motor stopped";
          }
        }
      }
    }
  }
};

/**
 * @brief Main entry point for motor diagnostics node
 * @param argc Argument count
 * @param argv Argument values
 * @return Exit status
 */
int main(int argc, char* argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MotorDiagnosticsNode>());
  rclcpp::shutdown();
  return 0;
}
