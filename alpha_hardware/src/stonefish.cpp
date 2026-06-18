#include <hardware_interface/system_interface.hpp>
#include <hardware_interface/handle.hpp>
#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <builtin_interfaces/msg/time.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <algorithm>
#include <cctype>
#include <cmath>
#include <limits>
#include <numeric>
#include <string>
#include <vector>

using CallbackReturn = hardware_interface::CallbackReturn;
using namespace hardware_interface;

class alpha_stonefish_hardware : public hardware_interface::SystemInterface {
public:
    CallbackReturn on_init(const hardware_interface::HardwareInfo &info) override {
        if (SystemInterface::on_init(info) != CallbackReturn::SUCCESS) {
            return CallbackReturn::ERROR;
        }

        joint_positions_.resize(info.joints.size(), 0.0);
        joint_velocities_.resize(info.joints.size(), 0.0);
        joint_efforts_.resize(info.joints.size(), 0.0);
        joint_position_commands_.resize(info.joints.size(), std::numeric_limits<double>::quiet_NaN());
        joint_velocity_commands_.resize(info.joints.size(), std::numeric_limits<double>::quiet_NaN());
        control_modes_.resize(info.joints.size(), ControlMode::kNone);
        joint_names_.resize(info.joints.size());

        for (size_t i = 0; i < info.joints.size(); ++i) {
            joint_names_[i] = info.joints[i].name;
        }
        configure_gripper_mapping();

        desired_joint_states_topic_ = get_hardware_parameter(
            info, "desired_joint_states_topic", "/cirtesub/alpha/desired_joint_states");
        joint_states_topic_ = get_hardware_parameter(
            info, "joint_states_topic", "/cirtesub/stonefish/alpha/joint_states");
        normalized_joint_states_topic_ = get_hardware_parameter(
            info, "normalized_joint_states_topic", "/cirtesub/alpha/joint_states");

        node_ = rclcpp::Node::make_shared(build_node_name(info.name));
        joint_command_pub_ = node_->create_publisher<sensor_msgs::msg::JointState>(
            desired_joint_states_topic_, 10);
        normalized_joint_state_pub_ = node_->create_publisher<sensor_msgs::msg::JointState>(
            normalized_joint_states_topic_, 10);

        joint_state_sub_ = node_->create_subscription<sensor_msgs::msg::JointState>(
            joint_states_topic_, 10,
            std::bind(&alpha_stonefish_hardware::joint_state_callback, this, std::placeholders::_1));

        return CallbackReturn::SUCCESS;
    }

    std::vector<hardware_interface::StateInterface> export_state_interfaces() override {
        std::vector<StateInterface> state_interfaces;
        for (size_t i = 0; i < joint_names_.size(); ++i) {
            state_interfaces.emplace_back(StateInterface(joint_names_[i], HW_IF_POSITION, &joint_positions_[i]));
            state_interfaces.emplace_back(StateInterface(joint_names_[i], HW_IF_VELOCITY, &joint_velocities_[i]));
            state_interfaces.emplace_back(StateInterface(joint_names_[i], HW_IF_EFFORT, &joint_efforts_[i]));
        }
        return state_interfaces;
    }

    std::vector<hardware_interface::CommandInterface> export_command_interfaces() override {
        std::vector<CommandInterface> command_interfaces;
        for (size_t i = 0; i < joint_names_.size(); ++i) {
            command_interfaces.emplace_back(CommandInterface(joint_names_[i], HW_IF_POSITION, &joint_position_commands_[i]));
            command_interfaces.emplace_back(CommandInterface(joint_names_[i], HW_IF_VELOCITY, &joint_velocity_commands_[i]));
        }
        return command_interfaces;
    }

    hardware_interface::return_type read(const rclcpp::Time &time, const rclcpp::Duration &period) override {
        (void)time;
        (void)period;
        rclcpp::spin_some(node_);
        return return_type::OK;
    }

    hardware_interface::return_type write(const rclcpp::Time &time, const rclcpp::Duration &period) override {
        (void)time;
        (void)period;
        auto msg = sensor_msgs::msg::JointState();
        msg.header.stamp = node_->get_clock()->now();

        bool has_valid_position = false;
        bool has_valid_velocity = false;

        for (size_t i = 0; i < control_modes_.size(); ++i) {
            if (control_modes_[i] == ControlMode::kPosition && !std::isnan(joint_position_commands_[i])) {
                has_valid_position = true;
            }
            if (control_modes_[i] == ControlMode::kVelocity && !std::isnan(joint_velocity_commands_[i])) {
                has_valid_velocity = true;
            }
        }

        if (has_valid_position) {
            msg.name = stonefish_joint_names_;
            msg.position = map_to_stonefish(joint_position_commands_);
        }
        if (has_valid_velocity) {
            msg.name = stonefish_joint_names_;
            msg.velocity = map_to_stonefish(joint_velocity_commands_);
        }

        if (has_valid_position || has_valid_velocity) {
            joint_command_pub_->publish(msg);
        }

        return hardware_interface::return_type::OK;
    }

    hardware_interface::return_type prepare_command_mode_switch(
        const std::vector<std::string> &start_interfaces,
        const std::vector<std::string> &stop_interfaces) override {

        for (const auto &interface : stop_interfaces) {
            for (size_t i = 0; i < joint_names_.size(); ++i) {
                if (interface == joint_names_[i] + "/" + HW_IF_POSITION) {
                    control_modes_[i] = ControlMode::kNone;
                } else if (interface == joint_names_[i] + "/" + HW_IF_VELOCITY) {
                    control_modes_[i] = ControlMode::kNone;
                    joint_velocity_commands_[i] = 0.0;
                    auto msg = sensor_msgs::msg::JointState();
                    msg.header.stamp = node_->get_clock()->now();
                    msg.name = stonefish_joint_names_;
                    msg.velocity = map_to_stonefish(joint_velocity_commands_);
                    joint_command_pub_->publish(msg);
                }
            }
        }

        for (const auto &interface : start_interfaces) {
            for (size_t i = 0; i < joint_names_.size(); ++i) {
                if (interface == joint_names_[i] + "/" + HW_IF_POSITION) {
                    control_modes_[i] = ControlMode::kPosition;
                } else if (interface == joint_names_[i] + "/" + HW_IF_VELOCITY) {
                    control_modes_[i] = ControlMode::kVelocity;
                    joint_velocity_commands_[i] = 0.0;
                    auto msg = sensor_msgs::msg::JointState();
                    msg.header.stamp = node_->get_clock()->now();
                    msg.name = stonefish_joint_names_;
                    msg.velocity = map_to_stonefish(joint_velocity_commands_);
                    joint_command_pub_->publish(msg);
                }
            }
        }

        return hardware_interface::return_type::OK;
    }

private:
    enum class ControlMode { kNone, kPosition, kVelocity };

    static std::string get_hardware_parameter(
        const hardware_interface::HardwareInfo & info,
        const std::string & key,
        const std::string & default_value)
    {
        const auto parameter = info.hardware_parameters.find(key);
        if (parameter == info.hardware_parameters.end() || parameter->second.empty()) {
            return default_value;
        }
        return parameter->second;
    }

    static std::string build_node_name(const std::string & hardware_name)
    {
        std::string node_name = "alpha_stonefish_hardware_";
        for (const char character : hardware_name) {
            if (std::isalnum(static_cast<unsigned char>(character))) {
                node_name.push_back(static_cast<char>(std::tolower(character)));
            } else {
                node_name.push_back('_');
            }
        }
        return node_name;
    }

    std::shared_ptr<rclcpp::Node> node_;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_command_pub_;
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr normalized_joint_state_pub_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_;
    std::string desired_joint_states_topic_;
    std::string joint_states_topic_;
    std::string normalized_joint_states_topic_;

    std::vector<std::string> joint_names_;
    std::vector<std::string> stonefish_joint_names_;
    std::vector<double> joint_positions_, joint_velocities_, joint_efforts_;
    std::vector<double> joint_position_commands_, joint_velocity_commands_;
    std::vector<ControlMode> control_modes_;
    std::string gripper_axis_joint_name_;
    std::string stonefish_gripper_joint_1_;
    std::string stonefish_gripper_joint_2_;
    size_t gripper_axis_index_{std::numeric_limits<size_t>::max()};
    double gripper_multiplier_{51.0};

    void configure_gripper_mapping() {
        stonefish_joint_names_.clear();
        gripper_axis_joint_name_.clear();
        stonefish_gripper_joint_1_.clear();
        stonefish_gripper_joint_2_.clear();
        gripper_axis_index_ = std::numeric_limits<size_t>::max();

        for (size_t i = 0; i < joint_names_.size(); ++i) {
            if (ends_with(joint_names_[i], "/axis_a")) {
                gripper_axis_index_ = i;
                gripper_axis_joint_name_ = joint_names_[i];
                continue;
            }
            stonefish_joint_names_.push_back(joint_names_[i]);
        }

        if (gripper_axis_index_ == std::numeric_limits<size_t>::max()) {
            return;
        }

        const auto prefix = gripper_axis_joint_name_.substr(
            0, gripper_axis_joint_name_.size() - std::string("axis_a").size());
        const bool right_arm = prefix.find("right") != std::string::npos;
        stonefish_gripper_joint_1_ = prefix + (right_arm ? "axis_a1R" : "axis_a1L");
        stonefish_gripper_joint_2_ = gripper_axis_joint_name_;
        stonefish_joint_names_.push_back(stonefish_gripper_joint_1_);
        stonefish_joint_names_.push_back(stonefish_gripper_joint_2_);
    }

    static bool ends_with(const std::string & value, const std::string & suffix) {
        return value.size() >= suffix.size() &&
            value.compare(value.size() - suffix.size(), suffix.size(), suffix) == 0;
    }

    std::vector<double> map_to_stonefish(const std::vector<double> & ros_values) const {
        std::vector<double> stonefish_values;
        stonefish_values.reserve(stonefish_joint_names_.size());

        for (size_t i = 0; i < joint_names_.size(); ++i) {
            if (i == gripper_axis_index_) {
                continue;
            }
            stonefish_values.push_back(sanitize_value(i < ros_values.size() ? ros_values[i] : 0.0));
        }

        if (gripper_axis_index_ == std::numeric_limits<size_t>::max()) {
            return stonefish_values;
        }

        const double gripper_value =
            sanitize_value(gripper_axis_index_ < ros_values.size() ? ros_values[gripper_axis_index_] : 0.0);
        const double jaw_value = gripper_value * gripper_multiplier_;
        stonefish_values.push_back(-jaw_value);
        stonefish_values.push_back(jaw_value);
        return stonefish_values;
    }

    static double sanitize_value(double value) {
        return std::isfinite(value) ? value : 0.0;
    }

    double map_from_stonefish_gripper(
        const sensor_msgs::msg::JointState::SharedPtr msg,
        const std::vector<double> & values) const
    {
        std::vector<double> jaw_values;
        for (size_t i = 0; i < msg->name.size(); ++i) {
            if (i >= values.size()) {
                continue;
            }
            if (msg->name[i] == stonefish_gripper_joint_1_ ||
                msg->name[i] == stonefish_gripper_joint_2_) {
                jaw_values.push_back(msg->name[i] == stonefish_gripper_joint_1_ ? -values[i] : values[i]);
            }
        }

        if (jaw_values.empty()) {
            return 0.0;
        }
        const double jaw_average = std::accumulate(jaw_values.begin(), jaw_values.end(), 0.0) /
            static_cast<double>(jaw_values.size());
        return jaw_average / gripper_multiplier_;
    }

    void update_gripper_state_from_stonefish(const sensor_msgs::msg::JointState::SharedPtr msg) {
        if (gripper_axis_index_ == std::numeric_limits<size_t>::max()) {
            return;
        }
        if (!msg->position.empty()) {
            joint_positions_[gripper_axis_index_] = map_from_stonefish_gripper(msg, msg->position);
        }
        if (!msg->velocity.empty()) {
            joint_velocities_[gripper_axis_index_] = map_from_stonefish_gripper(msg, msg->velocity);
        }
        if (!msg->effort.empty()) {
            joint_efforts_[gripper_axis_index_] = map_from_stonefish_gripper(msg, msg->effort);
        }
    }

    void joint_state_callback(const sensor_msgs::msg::JointState::SharedPtr msg) {
        update_gripper_state_from_stonefish(msg);
        for (size_t i = 0; i < msg->name.size(); ++i) {
            if (msg->name[i] == stonefish_gripper_joint_1_ ||
                msg->name[i] == stonefish_gripper_joint_2_) {
                continue;
            }
            auto it = std::find(joint_names_.begin(), joint_names_.end(), msg->name[i]);
            size_t index = std::numeric_limits<size_t>::max();
            if (it != joint_names_.end()) {
                index = std::distance(joint_names_.begin(), it);
            } else {
            }
            if (index != std::numeric_limits<size_t>::max()) {
                if (index == gripper_axis_index_) {
                    continue;
                }
                if (i < msg->position.size()) {
                    joint_positions_[index] = msg->position[i];
                }
                if (i < msg->velocity.size()) {
                    joint_velocities_[index] = msg->velocity[i];
                }
                if (i < msg->effort.size()) {
                    joint_efforts_[index] = msg->effort[i];
                }
            }
        }
        publish_normalized_joint_state(msg->header.stamp);
    }

    void publish_normalized_joint_state(const builtin_interfaces::msg::Time & stamp) {
        if (!normalized_joint_state_pub_) {
            return;
        }

        auto normalized_msg = sensor_msgs::msg::JointState();
        normalized_msg.header.stamp = stamp;
        normalized_msg.name = joint_names_;
        normalized_msg.position = joint_positions_;
        normalized_msg.velocity = joint_velocities_;
        normalized_msg.effort = joint_efforts_;
        normalized_joint_state_pub_->publish(normalized_msg);
    }
    
};

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(alpha_stonefish_hardware, hardware_interface::SystemInterface)
